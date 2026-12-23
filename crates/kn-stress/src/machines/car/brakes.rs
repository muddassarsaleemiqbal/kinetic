//! The car's foot brake: a pedal, the vacuum booster on its engine's manifold, a tandem master cylinder ([`Master`]) and two
//! circuits, each to one front wheel and the rear one across from it, so that one left whole still stops the car straight.
//!
//! Each wheel's pads clamp a disc that takes the car's work as heat ([`Corner`]) and gives it to the air, and to the fluid behind its piston. What
//! goes wrong is what goes wrong in them: fluid three years old boils there on a long hill, and the pedal goes to the
//! floor on its steam ([`VapourLock`]); the steel pipe to the back rusts through in salt and bursts at the hardest stop
//! ([`RustedPipe`]), and half the brakes go with it; water on a hot disc warps it, and the pedal pulses under the foot
//! ([`Disc`]); hot pads fade ([`Pad`]). A front caliper's boot tears, and its piston rusts fast in its bore ([`RustedFit`]): it presses
//! late and light, the car pulls to the other side, and off the pedal it goes on dragging until its disc glows.

use core::f64::consts::PI;

use kn_corrosion::{Class, Finish, Metal, Segment, Surface};
use kn_couple_damage::{RustedFit, RustedPipe, VapourLock};
use kn_couple_machines::{Booster, BoosterSpec};
use kn_net::fluid::{Cylinder, Fluid, Leak, Master, Volume};
use kn_net::{Domain, Handle, Network, Node, PortMotion, Settings};
use kn_units::{
    CubicMeters, CubicMetersPerSecond, Joules, JoulesPerKilogram, JoulesPerKilogramKelvin, Kelvin,
    KilogramsPerCubicMeter, Meters, MetersPerSecond, Newtons, PascalSeconds, Pascals, Seconds, SquareMeters,
};
use kn_wear::{BrakeFluid, Disc, Grade, Pad};

/// The pedal's lever.
const LEVER: f64 = 4.0;
/// The master cylinder's area, m² (23.8 mm), its pistons' strokes, m, and what draws them back, N.
const MASTER: (f64, f64, f64) = (4.45e-4, 0.017, 60.0);
/// Brake fluid at 40 °C (DOT 4: 1,050 kg/m³, 7 mm²/s), its give all the calipers', the hoses' and the pads': 5.3 cm³ at 67 bar.
const FLUID: Fluid = Fluid {
    density: KilogramsPerCubicMeter::new(1050.0),
    viscosity: PascalSeconds::new(0.007),
    bulk_modulus: Pascals::new(2.0e8),
    specific_heat: JoulesPerKilogramKelvin::new(2400.0),
    heating_value: JoulesPerKilogram::new(0.0),
};
/// Its steel pipes: outside, wall, m, how long one is, m, and what the steel holds, Pa (EN 10305-4's E235 or its like).
const PIPE: (f64, f64, f64, f64) = (4.75e-3, 0.7e-3, 3.0, 340e6);
/// How far out a caliper's piston stands, m, and the fluid behind it that boils, m³.
const HOME: f64 = 0.01;
const BEHIND: f64 = 3e-5;
/// The wheels' radius, m, and the air, K.
const WHEEL: f64 = super::CAR.1;
const AIR: f64 = 293.15;
/// How long its fluid has been in it where it is old, s (three years, past its change), and one of its pipes' winters.
const OLD: f64 = 3.0 * 3.156e7;
const WINTER: f64 = 5.0 * 3.156e7;
/// The length of a caliper's piston that gets wet behind a torn boot, and the clearance round it, m; and how long it has been torn, s
/// (two winters). Estimates: they leave a front one stuck by 11 of the 17 kN that a hard stop pushes it with.
const PISTON: (f64, f64) = (2e-3, 50e-6);
const TORN: f64 = 2.0 * 3.156e7;
/// How stiff a caliper and its pads are, N/m (an estimate: a quarter of a millimetre at the 25 kN of 100 bar), and what cast iron swells by, 1/K.
const STIFF: f64 = 1.0e8;
const SWELLS: f64 = 11e-6;

/// How its foot brake stands.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BrakeReading {
    /// The foot on the pedal, N, and what the air adds at the master cylinder, N.
    pub foot: f64,
    /// The air's share.
    pub air: f64,
    /// The higher of its circuits' pressures, Pa.
    pub line: f64,
    /// How far under the air outside its booster's front is, Pa.
    pub vacuum: f64,
    /// What the brakes hold the car back with, N.
    pub holds: f64,
    /// Both its circuits' pressures, Pa.
    pub circuits: [f64; 2],
    /// How far the pedal has gone down, m, and whether it is on the floor.
    pub pedal: (f64, bool),
    /// The hottest front disc and rear disc, °C.
    pub discs: [f64; 2],
    /// The hottest fluid and what it boils at, °C.
    pub fluid: [f64; 2],
    /// Whether the pipe to the back has burst, and what its circuit has lost, m³.
    pub burst: (bool, f64),
    /// How thick and thin its worst disc is round it, m.
    pub warp: f64,
    /// What its left and its right wheels hold it back with, N, and what its front left piston's rust holds, N.
    pub sides: [f64; 2],
    /// See above.
    pub stuck: f64,
}

/// One wheel's brake.
struct Corner {
    caliper: Handle<Cylinder>,
    steam: VapourLock,
    piston: RustedFit,
    /// What its piston presses its pads with, N.
    clamp: Newtons,
    /// What a piston that does not follow gains on them over a step as the disc swells, and loses as they wear, N.
    squeeze: Newtons,
    disc: Disc,
    pad: Pad,
    /// How far out its pads rub, m, and what the air takes from it standing and for each m/s, W/K.
    rubs: f64,
    cools: (f64, f64),
    /// Its disc's temperature, K, and that of the caliper and the fluid behind its piston.
    heat: [f64; 2],
}

/// A caliper's new piston of `bore`.
const fn piston(bore: f64) -> RustedFit {
    let (wet, play) = PISTON;
    let m = Meters::new;
    let surface = Surface::new(Metal::CarbonSteel, Finish::Bare);
    RustedFit { across: m(bore), wet: m(wet), play: m(play), surface }
}

/// What a caliper and its piston hold, J/K; what comes to them through the pads, W/K; what the air takes from them standing and for each m/s; and what a disc's faces
/// give off as heat to look at (a rubbed iron's 0.55 of a black one).
const CALIPER: (f64, f64, (f64, f64)) = (1_600.0, 3.0, (0.7, 0.12));
const SHINES: f64 = 0.55 * 5.670_4e-8;

impl Corner {
    /// The `front` or a rear wheel's, at the end of a pipe from `line`.
    fn new(net: &mut Network<f64>, line: Node, front: bool) -> Self {
        // 57 mm pistons on vented discs 22 mm thick in front, 36 mm on 10 mm behind.
        let (bore, thick, swept, cools) =
            if front { (0.057, 0.022, 0.036, (2.4, 0.92)) } else { (0.036, 0.010, 0.033, (1.0, 0.37)) };
        let at = net.node(Domain::Hydraulic);
        let (outside, wall, long, _) = PIPE;
        let inside = outside - 2.0 * wall;
        // Hagen and Poiseuille's for its bore.
        let passes = PI * inside * inside * inside * inside / (128.0 * FLUID.viscosity.value() * long);
        net.add(Leak::new(line, at, CubicMetersPerSecond::new(1e5 * passes), Pascals::from_bar(1.0)));
        let m = Meters::new;
        let caliper = net.add(Cylinder::new(at, Node::REFERENCE, m(bore), m(0.0), m(0.02), FLUID));
        let volume = net.add(Volume::new(at, CubicMeters::new(1e-6), FLUID));
        Self {
            caliper,
            piston: piston(bore),
            clamp: Newtons::ZERO,
            squeeze: Newtons::ZERO,
            steam: VapourLock::new(BrakeFluid::fresh(Grade::Dot4), volume, CubicMeters::new(BEHIND)),
            disc: Disc::new(m(thick), m(0.9 * thick), SquareMeters::new(swept)),
            pad: Pad::semi_metallic(SquareMeters::new(if front { 1e-2 } else { 6e-3 }), m(0.011)),
            rubs: 0.115,
            cools,
            heat: [AIR; 2],
        }
    }

    /// Before the network's step: its piston where the disc has it, `turned` round at `rate`, and its fluid as hot as it is.
    fn prepare(&self, net: &mut Network<f64>, (turned, rate): (f64, f64)) {
        let half = 0.5 * self.disc.warp().value();
        let motion = PortMotion::Sliding {
            travel: Meters::new(HOME - half * libm::cos(turned)),
            rate: MetersPerSecond::new(half * libm::sin(turned) * rate),
        };
        net.set_motion(self.caliper, motion);
        self.steam.sample(net, Kelvin::new(self.heat[1]).unwrap_or(Kelvin::STANDARD_AMBIENT));
    }

    /// After it: what it holds the wheel with, N·m, turning at `rate` under a car at `speed`; its disc and its caliper warm
    /// and cool, and its pads wear.
    fn rub(&mut self, net: &Network<f64>, (rate, speed): (f64, f64), dt: f64) -> f64 {
        let push = net.get(self.caliper).map_or(0.0, |c| c.force().value()).max(0.0);
        self.clamp = self.piston.passes(Newtons::new(push), self.clamp + self.squeeze).max(Newtons::ZERO);
        let clamp = self.clamp.value();
        let [disc, fluid] = self.heat;
        let at = Kelvin::new(disc).unwrap_or(Kelvin::STANDARD_AMBIENT);
        let torque = 2.0 * self.pad.friction_at(at) * self.disc.grabs() * clamp * self.rubs;
        let work = torque * rate.abs();
        let spent = Joules::new(work * dt);
        let worn = self.pad.absorb(spent, at);
        let thick = self.disc.thickness().value();
        self.disc.wear(CubicMeters::new(2.0 * worn.value() * self.pad.area.value()), self.pad.scrapes());
        let thinner = thick - self.disc.thickness().value();
        self.disc.scrape(spent);
        let (holds, through, (still, moving)) = CALIPER;
        let across = through * (disc - fluid);
        let shines = |t: f64| 2.0 * SHINES * self.disc.swept.value() * t * t * t * t;
        let gives = (self.cools.0 + self.cools.1 * speed) * (disc - AIR) + shines(disc) - shines(AIR);
        self.heat = [
            disc + (work - across - gives) * dt / self.disc.holds().value(),
            fluid + (across - (still + moving * speed) * (fluid - AIR)) * dt / holds,
        ];
        let swells = SWELLS * self.disc.thickness().value() * (self.heat[0] - disc);
        self.squeeze = Newtons::new(STIFF * (swells - 2.0 * worn.value() - thinner));
        torque
    }
}

/// The foot brake.
pub(super) struct Brakes {
    booster: Booster,
    net: Network<f64>,
    master: Handle<Master>,
    lines: [Node; 2],
    /// Front left and rear right on the first circuit, front right and rear left on the second.
    corners: [Corner; 4],
    pipe: RustedPipe,
    foot: f64,
    /// The speed the driver keeps it to on the pedal, m/s, and what they have come to press with for it, N.
    keeps: Option<f64>,
    presses: f64,
    turned: f64,
    reading: BrakeReading,
}

impl Brakes {
    pub(super) fn new() -> Self {
        let booster = Booster::new(BoosterSpec::single(10.0), Pascals::new(super::OUTSIDE));
        let mut net = Network::new(Settings::default());
        let lines = [0; 2].map(|_| net.node(Domain::Hydraulic));
        let (area, stroke, spring) = MASTER;
        let area = SquareMeters::new(area);
        let master = net.add(Master::new(lines, area, [Meters::new(stroke); 2], Newtons::new(spring)));
        for line in lines {
            net.add(Volume::new(line, CubicMeters::new(5e-6), FLUID));
        }
        let [one, two] = lines;
        let corners = [(one, true), (one, false), (two, true), (two, false)].map(|(l, f)| Corner::new(&mut net, l, f));
        let (outside, wall, _, holds) = PIPE;
        let coat = Surface::new(Metal::CarbonSteel, Finish::Bare);
        let size = (Meters::new(outside), Meters::new(wall));
        let pipe = RustedPipe::new(&mut net, size, Pascals::new(holds), coat, (one, FLUID));
        Self {
            booster,
            net,
            master,
            lines,
            corners,
            pipe,
            foot: 0.0,
            keeps: None,
            presses: 0.0,
            turned: 0.0,
            reading: BrakeReading::default(),
        }
    }

    /// The driver's foot on the pedal, N.
    pub(super) const fn press(&mut self, foot: f64) {
        self.foot = foot;
        self.keeps = None;
    }

    /// The driver keeps it to `speed`, m/s, down a hill with the pedal, or no longer does.
    pub(super) const fn keep(&mut self, speed: Option<f64>) {
        self.keeps = speed;
        self.foot = 0.0;
        self.presses = 0.0;
    }

    /// Whether the driver keeps it to a speed.
    pub(super) const fn is_keeping(&self) -> bool {
        self.keeps.is_some()
    }

    pub(super) const fn reading(&self) -> BrakeReading {
        self.reading
    }

    /// Changes its fluid, or puts in it what three years unchanged leave there; and says whether it is old now.
    pub(super) fn change_fluid(&mut self) -> bool {
        let old = self.corners.iter().all(|c| c.steam.fluid.water == 0.0);
        for c in &mut self.corners {
            c.steam.fluid = BrakeFluid::fresh(Grade::Dot4);
            if old {
                c.steam.fluid.soak(Seconds::new(OLD));
            }
        }
        old
    }

    /// Five more years by the sea or on salted roads for the pipe to the back, its coat long gone; and says what is left of its wall, m.
    pub(super) fn rust(&mut self) -> f64 {
        let winters = [Segment { duration: Seconds::new(WINTER), class: Class::C5 }];
        self.pipe.surface.advance_calendar(Seconds::new(WINTER), &winters);
        self.pipe.wall_now().value()
    }

    /// Its front left caliper's boot tears and two salted winters get in behind it, or the caliper is overhauled; and says whether its piston is stuck now.
    pub(super) fn tear_boot(&mut self) -> bool {
        let [first, ..] = &mut self.corners;
        if first.piston.filled() > 0.0 {
            first.piston.surface = Surface::new(Metal::CarbonSteel, Finish::Bare);
        } else {
            first.piston.stand(Seconds::new(TORN), Class::C5);
        }
        first.piston.filled() > 0.0
    }

    /// Water on its discs; and says whether it cracked one now.
    pub(super) fn splash(&mut self) -> bool {
        let mut cracked = false;
        for c in &mut self.corners {
            cracked |= c.disc.splash(Kelvin::new(c.heat[0]).unwrap_or(Kelvin::STANDARD_AMBIENT));
        }
        cracked
    }

    /// What the driver presses with to keep it to its speed at `speed`.
    fn drives(&mut self, speed: f64, dt: f64) {
        let Some(keeps) = self.keeps else { return };
        let over = speed - keeps;
        self.presses = (self.presses + 12.0 * over * dt).clamp(0.0, 400.0);
        let asks = (self.presses + 30.0 * over).clamp(0.0, 400.0);
        self.foot += (asks - self.foot).clamp(-1_500.0 * dt, 600.0 * dt);
    }

    /// A step with `manifold` Pa at the booster's hose and the car at `speed`, m/s; what the brakes hold it back with, N.
    pub(super) fn step(&mut self, manifold: f64, speed: f64, dt: f64) -> f64 {
        self.drives(speed, dt);
        let air = (Pascals::new(manifold), Pascals::new(super::OUTSIDE));
        let moved = self.net.get(self.master).map_or(Meters::ZERO, Master::moved);
        let push = self.booster.step(Newtons::new(LEVER * self.foot), air, moved, Seconds::new(dt));
        if let Some(m) = self.net.get_mut(self.master) {
            m.press(push.total);
        }
        let rate = speed / WHEEL;
        self.turned = (self.turned + rate * dt) % (2.0 * PI);
        for c in &self.corners {
            c.prepare(&mut self.net, (self.turned, rate));
        }
        // A step it could not solve leaves its fluid as it was.
        let _ = self.net.step(Seconds::new(dt));
        self.pipe.sample(&mut self.net);
        let Self { net, corners, .. } = self;
        // Front left, rear right, front right, rear left.
        let [a, b, c, d] = corners.each_mut().map(|c| c.rub(net, (rate, speed.abs()), dt));
        let (left, right) = (a + d, b + c);
        let torque = left + right;
        let circuits = self.lines.map(|n| self.net.potential(n));
        let [front, _] = self.booster.pressures();
        let master = self.net.get(self.master);
        let hottest = |of: fn(&Corner) -> f64, k: usize| {
            self.corners.iter().skip(k).step_by(2).map(of).fold(0.0_f64, f64::max) - 273.15
        };
        let fluid = |c: &Corner| c.heat[1];
        self.reading = BrakeReading {
            foot: self.foot,
            air: push.air.value(),
            line: circuits.into_iter().fold(0.0, f64::max),
            vacuum: super::OUTSIDE - front.value(),
            holds: torque / WHEEL,
            circuits,
            pedal: (LEVER * master.map_or(0.0, |m| m.moved().value()), master.is_some_and(Master::is_down)),
            discs: [0, 1].map(|k| hottest(|c| c.heat[0], k)),
            fluid: [hottest(fluid, 0).max(hottest(fluid, 1)), self.boils()],
            burst: (self.pipe.burst(), master.map_or(0.0, |m| m.taken()[0].value())),
            sides: [left / WHEEL, right / WHEEL],
            stuck: self.corners[0].piston.holds().value(),
            warp: self.corners.iter().map(|c| c.disc.warp().value()).fold(0.0, f64::max),
        };
        self.reading.holds
    }

    /// What its fluid boils at, °C.
    fn boils(&self) -> f64 {
        let [first, ..] = &self.corners;
        first.steam.fluid.boiling_point().to_celsius()
    }
}
