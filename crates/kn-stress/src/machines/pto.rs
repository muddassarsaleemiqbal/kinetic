//! Bench 4's PTO station (DT-07 with a real engine, plan 1.19): MECH-05's 4.5 L diesel on its governor drives a
//! tractor's independent 540 rpm PTO into a baler. `kn-couple-machines`' DT-07 case (`src/tests/pto.rs`) checks the
//! same driveline behind a droop line; here the engine is the cycle-resolved one, as plan 1.19's T1 and T6 re-runs ask.
//!
//! The driveline is DT-07's: crank (3 kg·m², **estimate**) → the PTO's wet clutch (eight faces, 900 N·m) and its
//! 2,000:540 gear, with its brake (six faces, 1,000 N·m) → stub (0.05 kg·m²) → a shear bolt (one M8 class 8.8 in
//! double shear, rated 1,500 N·m) → the implement's shaft (0.05 kg·m²) → an overrunning clutch → the baler's rotor
//! (40 kg·m², its drag 2 N·m·s/rad, **estimates**). A jam is a brake on the rotor that grips at once. The governor's
//! no-load speed is DT-07's, 8 % over 2,000 rpm, on a 7.5 % droop, so the light rotor runs at about 583 rpm. Set
//! lower, to run it at 540, the soft start's lock-up shears the bolt now and then: the clutch has ramped to about
//! 1,290 N·m at the stub when it locks, and the engine's firing pulses add up to 210 N·m more there (decision §395). The clutch's pressure is ramped toward its 900 N·m over 12 s (DT-07's soft start, an **estimate**).
//!
//! In a tight headland turn the shaft is bent at the tractor alone. A plain joint there ([`HookeJoint`]) turns the tube ahead of its stub and behind it, by `(1 − cos β) / (1 + cos β)` rad
//! twice a turn, and the tube's spring hammers the baler's drive by that. A wide-angle one ([`CvJoint`]) turns it evenly.

use core::f64::consts::PI;

pub use kn_couple_machines::PtoState;
use kn_couple_machines::{PtoEnd, PtoShaft, PtoShaftSpec};
use kn_drivetrain::clutch::{CamClutch, CamClutchSpec, SlipClutch, SlipClutchSpec};
use kn_drivetrain::clutch::{Clutch, ClutchSpec, Freewheel, ShearBolt, Stribeck, WetSpec};
use kn_drivetrain::pto::TractorPto;
use kn_drivetrain::shaft::{CvJoint, HookeJoint, ShaftTube, Torsion, TorsionSpec};
use kn_drivetrain::{Handle, Shaft};
use kn_engine::engine::{Engine, Inputs};
use kn_engine::governor::Governor;
use kn_math::DVec3;
use kn_physics::World;
use kn_units::Radians;
use kn_units::{JoulesPerKelvin, Kelvin, KilogramMetersSquared, Meters, NewtonMeters, Newtons, PascalSeconds, Pascals};
use kn_units::{RadiansPerSecond, Seconds, SquareMeters, WattsPerKelvin};

use super::specs::four_five;
use super::stand::Stand;

const DT: f64 = 1.0 / 240.0;
/// The engine speed that turns the PTO at 540 rpm, rad/s.
pub const AT_540: f64 = 2000.0 * PI / 30.0;
/// The governor's no-load speed over 2,000 rpm (DT-07's droop line).
pub const NO_LOAD: f64 = 1.08;
/// The PTO's gear, engine over stub.
const RATIO: f64 = 2000.0 / 540.0;
/// The soft start's ramp, s.
const SOFT: f64 = 12.0;
/// The rotor's inertia, kg·m², and its drag, N·m·s/rad (DT-07's, **estimates**).
const ROTOR: (f64, f64) = (40.0, 2.0);
/// The engine torque filter's time constant, s.
const SMOOTH: f64 = 0.25;
/// The rotor's speed under which what holds it back fades out with it, rad/s: a crop does not turn it back.
const CREEPS: f64 = 1.0;
/// The jam's grip once applied, N (on a 0.2–0.3 m disc of friction 0.5: far past the bolt).
const JAM: f64 = 1e6;

/// A wet pack of `faces` (DT-07's).
pub(super) fn pack(faces: f64) -> WetSpec {
    WetSpec {
        plates: ClutchSpec {
            faces,
            outer: Meters::new(0.1),
            inner: Meters::new(0.07),
            friction: Stribeck::flat(0.12),
            runaway: KilogramMetersSquared::new(0.0),
        },
        piston: SquareMeters::new(0.01),
        spring: Newtons::new(500.0),
        oil: PascalSeconds::new(0.02),
        gap: Meters::new(1.5e-4),
    }
}

/// What saves the baler's drive from a jam, each set at 1,500 N·m.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Limiter {
    /// DT-07's shear bolt.
    #[default]
    Bolt,
    /// A spring-loaded slip clutch.
    Slip,
    /// A cam clutch that cuts out.
    Cam,
    /// The bolt, and the shaft bent at the tractor by [`BENT`] in a headland turn, on a plain universal joint.
    Bent,
    /// The same on a wide-angle joint.
    Wide,
}

impl Limiter {
    /// Each, in the order the lab steps round them.
    pub const ALL: [Self; 5] = [Self::Bolt, Self::Slip, Self::Cam, Self::Bent, Self::Wide];

    /// Its name on a panel.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Bolt => "a shear bolt",
            Self::Slip => "a slip clutch",
            Self::Cam => "a cam clutch",
            Self::Bent => "a shear bolt, its shaft bent 25° in a turn on a plain joint",
            Self::Wide => "a shear bolt, its shaft bent 25° in a turn on a wide-angle joint",
        }
    }
}

/// What every limiter is set for, N·m.
const SETTING: f64 = 1500.0;
/// How far the shaft is bent at the tractor in a headland turn, rad: 25°, a plain joint's most at work; and the tube's damping, a share of critical (an estimate).
const BENT: f64 = 25.0 * PI / 180.0;
const RINGS: f64 = 0.05;
/// How many times its setting a winter's rust adds to a slip clutch.
const WINTER: f64 = 3.0;

/// The PTO shaft's tube, 42 by 35 mm of S355, a metre between its joints (a size-four shaft's, an **estimate**): it twists
/// off at 2.4 kN·m.
const fn tube() -> ShaftTube {
    ShaftTube::s355(Meters::new(0.042), Meters::new(0.035), Meters::new(1.0))
}

/// The slip clutch: four faces of 160 by 100 mm and 8 kg of plates (**estimates**).
pub(super) fn slip_clutch() -> SlipClutchSpec {
    SlipClutchSpec {
        plates: ClutchSpec {
            faces: 4.0,
            outer: Meters::new(0.080),
            inner: Meters::new(0.050),
            friction: Stribeck::organic(0.35, 0.32),
            runaway: KilogramMetersSquared::new(0.05),
        },
        setting: NewtonMeters::new(SETTING),
        capacity: JoulesPerKelvin::new(8.0 * 460.0),
        cooling: WattsPerKelvin::new(15.0),
    }
}

/// The limiter fitted, and the PTO shaft before it, which the bolt's station has none of (DT-07's).
#[derive(Clone, Copy)]
enum Fitted {
    Bolt(Handle<ShearBolt>),
    Slip(Handle<SlipClutch>, Option<Handle<ShearBolt>>),
    Cam(Handle<CamClutch>, Option<Handle<ShearBolt>>),
}

/// The PTO shaft as two bodies hold it ([`kn_couple_machines::PtoShaft`]), in place of a stiff one: the shaft of its tubes, and the most torque it has carried.
struct Bent {
    shaft: PtoShaft,
    tube: Shaft,
    peak: f64,
}

/// What that shaft shows.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BentReading {
    /// Its joints in the world, and how far each is bent, rad.
    pub at: [DVec3; 2],
    /// See `at`.
    pub bent: [f64; 2],
    /// Its length between them, m, and the force that pushes them apart, N.
    pub long: (f64, f64),
    /// How far its tubes have turned, rad, and how fast they do, rad/s.
    pub turned: (f64, f64),
    /// Its torque now and the most it has been, N·m.
    pub torque: (f64, f64),
    /// The share of its worse joint's life that is spent, of its grease that is left, and its lash, rad.
    pub worn: [f64; 3],
    /// What has become of it.
    pub state: PtoState,
}

/// A size-four shaft of the tube above that telescopes from 0.7 to 1.35 m, its yokes striking each other at 75° (estimates).
fn telescopes() -> PtoShaftSpec {
    PtoShaftSpec {
        closed: Meters::new(0.7),
        open: Meters::new(1.35),
        profile: Meters::new(0.045),
        friction: 0.1,
        strength: tube().breaks(),
        most: kn_units::Radians::new(75.0_f64.to_radians()),
        rating: kn_wear::JointRating::farm(),
    }
}

/// What the station shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PtoReading {
    /// Time, s.
    pub time: f64,
    /// The engine's speed, rpm.
    pub engine_rpm: f64,
    /// The engine's brake torque, N·m, smoothed over its firing pulses (a 0.25 s first-order filter).
    pub engine_torque: f64,
    /// The PTO stub's speed, rpm.
    pub stub_rpm: f64,
    /// The baler rotor's speed, rpm.
    pub rotor_rpm: f64,
    /// Whether the PTO is engaged.
    pub engaged: bool,
    /// Whether the PTO's clutch is locked.
    pub locked: bool,
    /// The shear bolt's peak torque, N·m.
    pub bolt_peak: f64,
    /// Whether the shear bolt has sheared.
    pub sheared: bool,
    /// Whether the rotor is jammed.
    pub jammed: bool,
    /// Whether the overrunning clutch is carrying the drive.
    pub driving: bool,
    /// The slip clutch, if that is what is fitted: whether it slips, its plates' temperature, °C, the torque it holds now,
    /// N·m, and whether rust has seized it.
    pub slip: Option<(bool, f64, f64, bool)>,
    /// The cam clutch, if that is what is fitted: whether it is cut out.
    pub cut_out: Option<bool>,
    /// The PTO shaft's highest torque, N·m, and whether it has twisted off, where a limiter other than the bolt is fitted.
    pub shaft: Option<(f64, bool)>,
}

/// The PTO station.
pub struct PtoRig {
    stand: Stand,
    engine: Engine,
    crank: Shaft,
    stub: Shaft,
    rotor: Shaft,
    pto: Handle<TractorPto>,
    limiter: Fitted,
    bent: Option<Bent>,
    free: Handle<Freewheel>,
    jam: Handle<Clutch>,
    jammed: bool,
    /// The implement's drag, N·m·s/rad.
    drag: f64,
    /// What the implement takes besides its drag, N·m at the rotor.
    takes: f64,
    time: f64,
    torque: f64,
    reading: PtoReading,
}

impl PtoRig {
    /// Its engine, to read.
    #[must_use]
    pub const fn engine(&self) -> &Engine {
        &self.engine
    }

    /// The station, the engine at its governed speed and the PTO off. `None` if a part cannot be built.
    #[must_use]
    pub fn new() -> Option<Self> {
        Self::set(NO_LOAD)
    }

    /// The station with the governor's no-load speed at `over` × 2,000 rpm.
    #[must_use]
    pub fn set(over: f64) -> Option<Self> {
        Self::build(over, Limiter::Bolt, ROTOR, None)
    }

    /// The station with `limiter` in place of the bolt.
    #[must_use]
    pub fn with(limiter: Limiter) -> Option<Self> {
        Self::build(NO_LOAD, limiter, ROTOR, None)
    }

    /// The station with `limiter` and an implement of its own on it: its inertia, kg·m², and its drag, N·m·s/rad, at the PTO.
    #[must_use]
    pub fn driving(limiter: Limiter, implement: (f64, f64)) -> Option<Self> {
        Self::build(NO_LOAD, limiter, implement, None)
    }

    /// [`Self::driving`], its PTO shaft between two bodies of `world`, that bend it and draw it out. Step it with [`Self::step_in`]. `None` with a shear bolt, whose station has no shaft.
    #[must_use]
    pub fn between(world: &mut World, ends: [PtoEnd; 2], limiter: Limiter, implement: (f64, f64)) -> Option<Self> {
        (limiter != Limiter::Bolt).then_some(())?;
        Self::build(NO_LOAD, limiter, implement, Some((world, ends)))
    }

    fn build(
        over: f64,
        limiter: Limiter,
        implement: (f64, f64),
        held: Option<(&mut World, [PtoEnd; 2])>,
    ) -> Option<Self> {
        let mut stand = Stand::new(DT)?;
        let governor = Governor::placed(over * AT_540, 0.075, 3.0, 600.0, 6.0);
        let engine = Engine::new(four_five(Some(governor))?, 0.0, 101_325.0, 293.15, 363.15).ok()?;
        let crank = stand.shaft(3.0, 1.05 * AT_540)?;
        let (stub, line, rotor) = (stand.shaft(0.05, 0.0)?, stand.shaft(0.05, 0.0)?, stand.shaft(implement.0, 0.0)?);
        let pto = TractorPto::new(
            &mut stand.line,
            (crank, stub),
            RATIO,
            (pack(8.0), NewtonMeters::new(900.0)),
            (pack(6.0), NewtonMeters::new(1000.0)),
            Seconds::new(SOFT),
        );
        let pto = stand.line.add(pto);
        let from = turned(&mut stand, limiter, stub)?;
        let (limiter, bent) = fit(&mut stand, limiter, (from, line), held)?;
        let free = Freewheel::new(&mut stand.line, line, Some(rotor));
        let free = stand.line.add(free);
        let spec = ClutchSpec {
            faces: 2.0,
            outer: Meters::new(0.3),
            inner: Meters::new(0.2),
            friction: Stribeck::flat(0.5),
            runaway: KilogramMetersSquared::new(0.0),
        };
        let jam = Clutch::new(&mut stand.line, rotor, None, spec);
        let jam = stand.line.add(jam);
        let reading = PtoReading::default();
        Some(Self {
            stand,
            engine,
            crank,
            stub,
            rotor,
            pto,
            limiter,
            bent,
            free,
            jam,
            jammed: false,
            drag: implement.1,
            takes: 0.0,
            time: 0.0,
            torque: 0.0,
            reading,
        })
    }

    /// The step, s.
    #[must_use]
    pub const fn dt() -> f64 {
        DT
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> PtoReading {
        self.reading
    }

    /// Engages the PTO (its soft start) or, engaged, disengages it (its brake).
    pub fn toggle(&mut self) {
        if let Some(p) = self.stand.line.get_mut(self.pto) {
            if p.engaged() {
                p.disengage();
            } else {
                p.engage();
            }
        }
    }

    /// Has the implement hold its rotor back with `torque`, N·m, as long as it turns, from the next step on.
    pub const fn load(&mut self, torque: f64) {
        self.takes = torque;
    }

    /// Rusts the slip clutch together, as a winter out of doors does. `false` with none fitted.
    pub fn winter(&mut self) -> bool {
        let Fitted::Slip(c, _) = self.limiter else { return false };
        if let Some(c) = self.stand.line.get_mut(c) {
            c.seize(WINTER);
        }
        true
    }

    /// Jams the rotor, or frees it.
    pub fn jam(&mut self) {
        self.jammed = !self.jammed;
        if let Some(j) = self.stand.line.get_mut(self.jam) {
            j.set_clamp(Newtons::new(if self.jammed { JAM } else { 0.0 }));
        }
    }

    /// The shaft that two bodies hold, if it has one.
    #[must_use]
    pub fn bent(&self, world: &World) -> Option<BentReading> {
        let b = self.bent.as_ref()?;
        let shaft = &b.shaft;
        Some(BentReading {
            at: shaft.at(world)?,
            bent: shaft.angles().map(kn_units::Radians::value),
            long: (shaft.length().value(), shaft.thrust().value()),
            turned: self.stand.motion(b.tube),
            torque: (shaft.torque().value(), b.peak),
            worn: shaft
                .worn()
                .map(|w| [w.spent().0, w.spent().1, w.lash().value()])
                .into_iter()
                .fold([0.0, 1.0, 0.0], |a, b| if b[0] > a[0] { b } else { a }),
            state: shaft.state(),
        })
    }

    /// Puts a shaft that came apart back on, or a new one in place of one that broke; whether there is a whole one.
    pub fn renew(&mut self) -> bool {
        self.bent.as_mut().is_some_and(|b| {
            if b.shaft.state() == PtoState::Broken {
                b.peak = 0.0;
            }
            b.shaft.renew()
        })
    }

    /// Tears the boots of the shaft that two bodies hold, and works it on for `hours` as it now turns.
    pub fn toil(&mut self, hours: f64) {
        if let Some(b) = &mut self.bent {
            b.shaft.tear();
            b.shaft.toil(hours);
        }
    }

    /// One step with its shaft held by the bodies of `world`, before the world's own.
    pub fn step_in(&mut self, world: &mut World) {
        if let Some(b) = &mut self.bent {
            b.shaft.before(world, &mut self.stand.line);
        }
        self.step();
        if let Some(b) = &mut self.bent {
            b.shaft.after(world, &mut self.stand.line);
            b.peak = b.peak.max(b.shaft.torque().value().abs());
        }
    }

    /// One 240 Hz step: the engine's, the rotor's drag, the stand's.
    pub fn step(&mut self) {
        let (theta, omega) = self.stand.motion(self.crank);
        let out = self.engine.step(&Inputs::warm(theta, omega, DT, 1.0));
        self.stand.line.apply(self.crank, out.torque, out.damping);
        let turns = self.stand.motion(self.rotor).1;
        self.stand.line.apply(self.rotor, -self.takes * (turns / CREEPS).clamp(0.0, 1.0), self.drag);
        self.stand.step();
        self.time += DT;
        self.torque += (out.torque - out.damping * omega - self.torque) * DT / SMOOTH;
        let rpm = |s: Shaft| self.stand.motion(s).1 * 30.0 / PI;
        let pto = self.stand.line.get(self.pto);
        let line = &self.stand.line;
        let bolt = if let Fitted::Bolt(b) = self.limiter { line.get(b) } else { None };
        let slip = if let Fitted::Slip(c, _) = self.limiter { line.get(c) } else { None };
        let cam = if let Fitted::Cam(c, _) = self.limiter { line.get(c) } else { None };
        let shaft =
            if let Fitted::Slip(_, Some(s)) | Fitted::Cam(_, Some(s)) = self.limiter { line.get(s) } else { None };
        self.reading = PtoReading {
            time: self.time,
            engine_rpm: rpm(self.crank),
            engine_torque: self.torque,
            stub_rpm: rpm(self.stub),
            rotor_rpm: rpm(self.rotor),
            engaged: pto.is_some_and(TractorPto::engaged),
            locked: pto.is_some_and(|p| p.clutch().plates().sticking()),
            bolt_peak: bolt.map_or(0.0, |b| b.peak().value()),
            sheared: bolt.is_some_and(ShearBolt::sheared),
            jammed: self.jammed,
            driving: line.get(self.free).is_some_and(Freewheel::locked),
            slip: slip.map(|c| (c.slipping(), c.temperature().to_celsius(), c.holds().value(), c.seized())),
            cut_out: cam.map(CamClutch::out),
            shaft: self
                .bent
                .as_ref()
                .map(|b| (b.peak, b.shaft.state() != PtoState::Whole))
                .or_else(|| shaft.map(|s| (s.peak().value(), s.sheared()))),
        };
    }

    /// Runs `seconds` more.
    pub fn run(&mut self, seconds: f64) {
        let end = self.time + seconds;
        while self.time < end - 0.5 * DT {
            self.step();
        }
    }
}

/// In a headland turn, the joint that the shaft is bent at behind `stub`, and its tube: what the limiter is then turned by. Otherwise the stub itself.
fn turned(stand: &mut Stand, limiter: Limiter, stub: Shaft) -> Option<Shaft> {
    if !matches!(limiter, Limiter::Bent | Limiter::Wide) {
        return Some(stub);
    }
    let (yoke, end) = (stand.shaft(0.02, 0.0)?, stand.shaft(0.03, 0.0)?);
    if limiter == Limiter::Bent {
        let joint = HookeJoint::new(&mut stand.line, stub, yoke, Radians::new(BENT));
        stand.line.add(joint);
    } else {
        let _ = CvJoint::new(&mut stand.line, stub, yoke);
    }
    let made = tube();
    let stiffness = TorsionSpec::tube(81e9, made.diameters.0.value(), made.diameters.1.value(), made.length.value());
    let damping = TorsionSpec::damping_for(RINGS, stiffness, 0.05);
    let spec = TorsionSpec { stiffness: Some(stiffness), damping, lash: Radians::ZERO };
    let twists = Torsion::new(&mut stand.line, (yoke, 1.0), (end, -1.0), spec);
    stand.line.add(twists);
    Some(end)
}

/// Fits `limiter` from the PTO's stub to the implement's shaft, behind a stiff PTO shaft or one that two bodies hold.
fn fit(
    stand: &mut Stand,
    limiter: Limiter,
    (stub, line): (Shaft, Shaft),
    held: Option<(&mut World, [PtoEnd; 2])>,
) -> Option<(Fitted, Option<Bent>)> {
    if matches!(limiter, Limiter::Bolt | Limiter::Bent | Limiter::Wide) {
        // One M8 class 8.8 bolt in double shear: `A_s` = 36.6 mm² (ISO 898-1), `τ_u = α_v R_m` = 0.6 × 800 MPa
        // (EN 1993-1-8 Table 3.4), at the radius that rates it 1,500 N·m.
        let (area, shear) = (36.6e-6, 0.6 * 800e6);
        let radius = SETTING / (2.0 * shear * area);
        let bolt = ShearBolt::new(
            &mut stand.line,
            (stub, line),
            2.0,
            Pascals::new(shear),
            SquareMeters::new(area),
            Meters::new(radius),
        );
        return Some((Fitted::Bolt(stand.line.add(bolt)), None));
    }
    let hub = stand.shaft(0.05, 0.0)?;
    let (shaft, bent) = if let Some((world, ends)) = held {
        let tube = stand.shaft(0.02, 0.0)?;
        let shaft = PtoShaft::new(world, &mut stand.line, [stub, tube, hub], ends, telescopes()).ok()?;
        (None, Some(Bent { shaft, tube, peak: 0.0 }))
    } else {
        let shaft = ShearBolt::rated(&mut stand.line, (stub, hub), tube().breaks());
        (Some(stand.line.add(shaft)), None)
    };
    let fitted = if limiter == Limiter::Slip {
        let air = Kelvin::from_celsius(20.0)?;
        let c = SlipClutch::new(&mut stand.line, (hub, line), slip_clutch(), air);
        Fitted::Slip(stand.line.add(c), shaft)
    } else {
        let spec = CamClutchSpec {
            setting: NewtonMeters::new(SETTING),
            drag: 0.05,
            returns: RadiansPerSecond::new(200.0 * PI / 30.0),
            notches: 1.0,
        };
        let c = CamClutch::new(&mut stand.line, (hub, line), spec);
        Fitted::Cam(stand.line.add(c), shaft)
    };
    Some((fitted, bent))
}

#[cfg(test)]
mod tests;
