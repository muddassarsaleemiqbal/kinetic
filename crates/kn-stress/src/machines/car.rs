//! Bench 4's car (`machines-drivetrain.md` §3.1, §4.1, §4.2, §4.5): one car of 1,450 kg with one 2.0 L petrol four, and one of three
//! boxes that change for themselves, so what the box does is all that differs.
//!
//! - **Automatic:** a converter with its lock-up clutch, then a planetary train of six speeds ([`Automatic`]).
//! - **Twin clutch:** six speeds on two shafts, the next gear in before it is wanted ([`Dct`]); no converter, so it pulls away on
//!   its clutch.
//! - **Belt:** the same converter, then a belt between two pairs of cones ([`Cvt`]) that has the engine at the speed the
//!   accelerator asks for while the car catches up.
//!
//! Its tyres hold by friction, so a floored accelerator in first can spin them, and the engine is held back when they do.
//! In park a pawl drops into the output of the two with a converter. Its brakes are a foot on a pedal, helped by a booster on the engine's own
//! vacuum ([`BrakeReading`]): the key off, it helps a few times more and goes hard. Its cab has stood an hour in the sun, and its engine turns the
//! compressor that cools it ([`ClimateReading`]). Its coils fire its plugs, and what wets their leads or wears their gaps, or lets air in
//! behind its throttle, it answers as an engine does ([`Misfires`]).

use core::f64::consts::PI;

use kn_drivetrain::clutch::Clutch;
use kn_drivetrain::converter::{Converter, LockUp};
use kn_drivetrain::gearbox::{Automatic, AutomaticShafts, Cvt, Dct, Ratio, Synchro, SynchroBox};
use kn_drivetrain::pawl::ParkingPawl;
use kn_drivetrain::{Handle, Shaft};
use kn_engine::engine::{CamBelt, Engine, Inputs, Lighting, Source};
use kn_engine::governor::Governor;
use kn_units::{NewtonMeters, RadiansPerSecond};

use super::stand::Stand;

mod brakes;
mod climate;
mod faults;
pub(super) mod make;

pub use brakes::BrakeReading;
use brakes::Brakes;
use climate::Climate;
pub use climate::ClimateReading;
pub use faults::ValveReading;

const DT: f64 = 1.0 / 240.0;
const RPM: f64 = PI / 30.0;
/// The car's mass, kg, its wheels' radius, m, its drag area, m², and its rolling resistance's share of its weight.
const CAR: (f64, f64, f64, f64) = (1_450.0, 0.31, 0.65, 0.011);
/// What its driven tyres hold, N: nine tenths of the 55 % of its weight on them.
const GRIP: f64 = 0.9 * 0.55 * 1_450.0 * 9.806_65;
/// The driver's foot on its brake pedal, N, a firm stop's.
const STOPS: f64 = 150.0;
/// The air outside, Pa.
const OUTSIDE: f64 = 101_325.0;
/// The engine's idle, rad/s.
const IDLE: f64 = 800.0 * RPM;
/// What its starter turns the crank with from rest, N·m, and the speed it fades out at and lets go, rad/s.
const STARTER: (f64, f64) = (140.0, 350.0 * RPM);
/// The battery's voltage with the engine running and with its starter turning, V.
const BATTERY: [f64; 2] = [14.0, 10.0];
/// The gap of plugs 60 000 km past their time, m, and the hole a perished hose leaves behind the throttle, m².
const WORN_OUT: f64 = 1.8e-3;
const PERISHED: f64 = 25e-6;
/// 6 000 km at 100 km/h: the engine's speed, rpm, and how often each valve lands.
const LANDS: (f64, f64) = (3_000.0, 5.4e6);
/// How fast the belt's ratio is let change, a share a second.
const SWEEPS: f64 = 0.9;

/// Which box it has.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Gearing {
    /// The planetary automatic.
    Automatic,
    /// The twin clutch.
    Twin,
    /// The belt.
    Belt,
}

impl Gearing {
    /// All three, in the bench's order.
    pub const ALL: [Self; 3] = [Self::Automatic, Self::Twin, Self::Belt];

    /// Its name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Automatic => "six-speed automatic",
            Self::Twin => "six-speed twin clutch",
            Self::Belt => "belt and cones",
        }
    }

    /// Its axle's ratio.
    const fn axle(self) -> f64 {
        match self {
            Self::Automatic => 3.7,
            Self::Twin => 4.1,
            Self::Belt => 5.4,
        }
    }
}

/// Its lever.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Lever {
    /// Park.
    Park,
    /// Drive.
    Drive,
}

enum Fitted {
    Automatic { gearbox: Handle<Automatic>, lock: Handle<LockUp> },
    Twin(Handle<Dct>),
    Belt { belt: Handle<Cvt>, lock: Handle<LockUp> },
}

/// What the station shows.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CarReading {
    /// Time, s.
    pub time: f64,
    /// The road speed, km/h, and the hill, a fraction.
    pub road: f64,
    /// The hill.
    pub hill: f64,
    /// The engine's speed, rpm, and the box's input's.
    pub rpm: (f64, f64),
    /// The gear, 1 to 6, on the two that have gears; the ratio it is in, the input's turns for one of the output's.
    pub gear: Option<usize>,
    /// The ratio.
    pub ratio: f64,
    /// Whether it is changing gear.
    pub changing: bool,
    /// Whether its converter is locked up.
    pub locked: bool,
    /// How much faster its tyres turn than the road, a share.
    pub spin: f64,
    /// The force on the car, N, smoothed over a tenth of a second.
    pub push: f64,
    /// The fuel burnt, g.
    pub fuel: f64,
    /// Whether the pawl holds it.
    pub parked: bool,
    /// Whether its timing belt has parted, and whether its valves are bent.
    pub timing: (bool, bool),
    /// What keeps its engine from firing.
    pub misfires: Misfires,
    /// Its foot brake.
    pub brakes: BrakeReading,
    /// Its cab.
    pub climate: ClimateReading,
    /// Its gearbox's valves.
    pub valves: ValveReading,
}

/// Why its engine misses.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Misfires {
    /// The share of its last sixty sparks or so that did not jump.
    pub share: f64,
    /// What its first plug's last spark needed and had, kV.
    pub spark: [f64; 2],
    /// Its plugs' gap, m, and how wet their leads are, 0 to 1.
    pub gap: f64,
    /// See above.
    pub wet: f64,
    /// The hole behind its throttle, m², and its mixture's λ.
    pub leak: f64,
    /// See above.
    pub lambda: f64,
    /// How far its valves' seats have been beaten back, m.
    pub seats: f64,
}

/// The car.
pub struct CarRig {
    stand: Stand,
    engine: Engine,
    idle: Governor,
    gearing: Gearing,
    crank: Shaft,
    input: Shaft,
    output: Shaft,
    car: Shaft,
    fitted: Fitted,
    tyres: Handle<Clutch>,
    brakes: Handle<Clutch>,
    pedal: Brakes,
    /// The hole behind its throttle, m², and the share of its sparks that miss, with the counts it was last read from.
    leak: f64,
    missing: (f64, [u64; 2]),
    climate: Climate,
    key: bool,
    pawl: Handle<ParkingPawl>,
    lever: Lever,
    foot: f64,
    hill: f64,
    braked: bool,
    torque: f64,
    push: f64,
    /// How long since the last change, s.
    since: f64,
    time: f64,
}

/// The engine speeds a box with gears changes up and down at with the accelerator at `foot`, rad/s.
fn changes_at(foot: f64) -> (f64, f64) {
    let up = (1_700.0 + 4_000.0 * foot * foot) * RPM;
    (up, 0.5 * up)
}

impl CarRig {
    /// Its engine, to read.
    #[must_use]
    pub const fn engine(&self) -> &Engine {
        &self.engine
    }

    /// The car at rest on the flat in park, its engine idling. `None` if a part cannot be built.
    #[must_use]
    pub fn new(gearing: Gearing) -> Option<Self> {
        let mut stand = Stand::new(DT)?;
        let mut engine = Engine::new(make::engine()?, 0.0, OUTSIDE, 293.15, 363.15).ok()?;
        engine.cams = Some(CamBelt::car(true));
        engine.fit_ignition(Source::Coil { volts: BATTERY[0] });
        let (mass, wheel, ..) = CAR;
        let arm = wheel / gearing.axle();
        let crank = stand.shaft(if gearing == Gearing::Twin { 0.15 } else { 0.20 }, IDLE)?;
        let output = stand.shaft(4.0 * 0.8 / (gearing.axle() * gearing.axle()), 0.0)?;
        let car = stand.shaft(mass * arm * arm, 0.0)?;
        let (input, fitted) = Self::fit(&mut stand, gearing, crank, output)?;
        let tyres = Clutch::new(&mut stand.line, output, Some(car), make::plates(2.0, 0.2, 0.1, 0.9));
        let tyres = stand.line.add(tyres);
        let brakes = Clutch::new(&mut stand.line, car, None, make::plates(2.0, 0.2, 0.1, 0.4));
        let brakes = stand.line.add(brakes);
        let (drops, holds) = (RadiansPerSecond::new(4.0), NewtonMeters::new(1_500.0));
        let pawl = ParkingPawl::new(&mut stand.line, output, 9, drops, holds);
        let pawl = stand.line.add(pawl);
        let mut rig = Self {
            stand,
            engine,
            // A throttle barely off its stop gives torque far faster than one half open: some eight times its 160 N·m a full travel.
            idle: Governor::placed(IDLE, 0.0, 0.2, 1_200.0, 4.0),
            gearing,
            crank,
            input,
            output,
            car,
            fitted,
            tyres,
            brakes,
            pedal: Brakes::new(),
            leak: 0.0,
            missing: (0.0, [0; 2]),
            climate: Climate::new(),
            key: true,
            pawl,
            lever: Lever::Park,
            foot: 0.0,
            hill: 0.0,
            braked: false,
            torque: 0.0,
            push: 0.0,
            since: 0.0,
            time: 0.0,
        };
        rig.shift(Lever::Park);
        Some(rig)
    }

    /// Puts the box between `crank` and `output`: its input's shaft, and it.
    fn fit(stand: &mut Stand, gearing: Gearing, crank: Shaft, output: Shaft) -> Option<(Shaft, Fitted)> {
        if gearing == Gearing::Twin {
            let shafts = [stand.shaft(0.02, 0.0)?, stand.shaft(0.02, 0.0)?];
            let made = Dct::new(&mut stand.line, crank, shafts, output, make::twin());
            return Some((shafts[0], Fitted::Twin(stand.line.add(made))));
        }
        let turbine = stand.shaft(0.04, 0.0)?;
        let converter = Converter::new(&mut stand.line, crank, turbine, make::converter()?);
        stand.line.add(converter);
        let lock = LockUp::new(&mut stand.line, crank, turbine, make::lock_up());
        let lock = stand.line.add(lock);
        let fitted = if gearing == Gearing::Automatic {
            let mut inner = || stand.shaft(0.003, 0.0);
            let (small, large, carrier) = (inner()?, inner()?, inner()?);
            let shafts = AutomaticShafts { input: turbine, small, large, carrier, output };
            let made = Automatic::new(&mut stand.line, shafts, make::automatic());
            Fitted::Automatic { gearbox: stand.line.add(made), lock }
        } else {
            let made = Cvt::new(&mut stand.line, turbine, output, make::belt());
            Fitted::Belt { belt: stand.line.add(made), lock }
        };
        Some((turbine, fitted))
    }

    /// Which box it has.
    #[must_use]
    pub const fn gearing(&self) -> Gearing {
        self.gearing
    }

    /// Its lever.
    #[must_use]
    pub const fn lever(&self) -> Lever {
        self.lever
    }

    /// Moves its lever.
    pub fn shift(&mut self, lever: Lever) {
        self.lever = lever;
        if let Some(p) = self.stand.line.get_mut(self.pawl) {
            p.select(lever == Lever::Park && self.gearing != Gearing::Twin);
        }
        if let Fitted::Automatic { gearbox, .. } = self.fitted
            && let Some(b) = self.stand.line.get_mut(gearbox)
        {
            b.select(if lever == Lever::Park { Ratio::Neutral } else { Ratio::Forward(0) });
        }
    }

    /// The accelerator, 0 to 1.
    pub fn accelerate(&mut self, to: f64) {
        self.foot = to.clamp(0.0, 1.0);
    }

    /// The accelerator, 0 to 1.
    #[must_use]
    pub const fn accelerator(&self) -> f64 {
        self.foot
    }

    /// The hill it is on, a fraction.
    pub fn slope(&mut self, hill: f64) {
        self.hill = hill.clamp(-0.3, 0.3);
    }

    /// Puts the brakes on or lets them go; and says which.
    pub const fn brake(&mut self) -> bool {
        self.braked = !self.braked;
        self.pedal.press(if self.braked { STOPS } else { 0.0 });
        self.braked
    }

    /// Has the driver keep it to the speed it is at, down a hill on the pedal alone, or leave off; and says whether they do.
    pub fn keep(&mut self) -> bool {
        self.braked = false;
        let speed = self.stand.motion(self.car).1 * self.arm();
        self.pedal.keep((!self.pedal.is_keeping()).then_some(speed));
        self.pedal.is_keeping()
    }

    /// Leaves its brake fluid in for three years, or changes it; and says whether it is old.
    pub fn change_fluid(&mut self) -> bool {
        self.pedal.change_fluid()
    }

    /// Five more winters of salted roads on the bare steel of the brake pipe to its back; and says how much is left of the wall, m.
    pub fn rust_pipe(&mut self) -> f64 {
        self.pedal.rust()
    }

    /// The dust boot of its front left caliper tears and two salted winters rust its piston fast, or it is overhauled; and says whether it sticks now.
    pub fn tear_boot(&mut self) -> bool {
        self.pedal.tear_boot()
    }

    /// Turns its key off, or on, when its starter turns the engine until it runs; and says which.
    pub const fn turn_key(&mut self) -> bool {
        self.key = !self.key;
        self.key
    }

    /// Switches its air conditioning on or off; and says which.
    pub const fn cool(&mut self) -> bool {
        self.climate.switch()
    }

    /// Puts a stone through its air conditioning's condenser, or mends it and charges it afresh; and says which.
    pub fn hole(&mut self) -> bool {
        self.climate.hole()
    }

    fn arm(&self) -> f64 {
        CAR.1 / self.gearing.axle()
    }

    /// The gear next to `gear` that the engine should be in, if not that one, of a box whose input would turn at `at(g)` in gear `g`.
    fn next(&self, gear: usize, at: impl Fn(usize) -> f64) -> Option<usize> {
        if self.since < 0.4 {
            return None;
        }
        let (up, down) = changes_at(self.foot);
        if gear < 5 && at(gear) > up {
            return Some(gear + 1);
        }
        (gear > 0 && at(gear) < down && at(gear - 1) < 5_800.0 * RPM).then(|| gear - 1)
    }

    /// The box's controller, over the coming step.
    fn control(&mut self, engine: f64, input: f64, output: f64) {
        self.since += DT;
        let driving = self.lever == Lever::Drive;
        match self.fitted {
            Fitted::Automatic { gearbox, lock } => {
                let Some(b) = self.stand.line.get(gearbox) else { return };
                let (gear, spec, shifting) = (b.gear(), *b.spec(), b.shifting());
                let want = match gear {
                    Ratio::Forward(g) if !shifting => {
                        self.next(g, |g| output * spec.ratio(Ratio::Forward(g)).unwrap_or(0.0))
                    }
                    _ => None,
                };
                // What the box is given is the engine's torque as the converter has multiplied it, by the speeds.
                let slip = (input / engine.max(1.0)).clamp(0.0, 1.0);
                let raised = self.torque.max(0.0) * (1.0 + (1.0 - slip / 0.86).max(0.0));
                if let Some(b) = self.stand.line.get_mut(gearbox) {
                    b.set_input_torque(NewtonMeters::new(raised));
                    if let Some(g) = want {
                        b.select(Ratio::Forward(g));
                        self.since = 0.0;
                    }
                }
                self.lock(lock, !shifting && want.is_none());
            }
            Fitted::Twin(dct) => {
                let ratio = |g: usize| make::TWIN.get(g).copied().unwrap_or(1.0);
                let Some(b) = self.stand.line.get(dct) else { return };
                let (gear, shifting) = (b.gear(), b.shifting());
                let want = if shifting { None } else { self.next(gear, |g| output * ratio(g)) };
                // It pulls away with the engine held near its best, and closes as the two sides meet.
                let turning = output * ratio(gear);
                let meets = turning > 1_000.0 * RPM && (engine - turning).abs() < 20.0;
                let bite = ((engine - 950.0 * RPM) / (1_500.0 * RPM)).clamp(0.0, 1.0);
                let creeps = if self.foot > 0.02 || turning > 0.8 * IDLE { bite } else { 0.0 };
                if let Some(b) = self.stand.line.get_mut(dct) {
                    if !shifting {
                        b.launch(if !driving {
                            0.0
                        } else if meets || gear > 0 {
                            1.0
                        } else {
                            creeps
                        });
                    }
                    // The neighbour it is likelier to want, then the change once that is in.
                    let near = if engine > 0.75 * changes_at(self.foot).0 { gear + 1 } else { gear.saturating_sub(1) };
                    let next = want.unwrap_or(near.min(5));
                    b.preselect(next);
                    let home = matches!(b.boxes().get(next % 2).map(SynchroBox::state), Some(Synchro::Engaged(g)) if g == next / 2);
                    if want.is_some() && home && next % 2 != gear % 2 {
                        b.shift();
                        self.since = 0.0;
                    }
                }
            }
            Fitted::Belt { belt, lock } => {
                // The speed the accelerator asks of the engine, had through the pulleys.
                let asked = (1_300.0 + 4_300.0 * self.foot) * RPM;
                if let Some(b) = self.stand.line.get_mut(belt) {
                    let to = asked / output.max(1.0);
                    let by = SWEEPS * DT * b.ratio();
                    b.set_ratio(to.clamp(b.ratio() - by, b.ratio() + by));
                    let holds = if driving { 1.4 * 2.0 * self.torque.abs() + 60.0 } else { 0.0 };
                    b.set_clamp(b.clamp_for(NewtonMeters::new(holds)));
                }
                self.lock(lock, true);
            }
        }
    }

    fn lock(&mut self, lock: Handle<LockUp>, allowed: bool) {
        let driving = self.lever == Lever::Drive;
        if let Some(l) = self.stand.line.get_mut(lock) {
            l.allow(allowed && driving);
        }
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let (theta, engine) = self.stand.motion(self.crank);
        let rate = |s: Shaft| self.stand.motion(s).1;
        let (input, output, car) = (rate(self.input), rate(self.output), rate(self.car));
        self.control(engine, input, output);
        let (mass, _, area, rolls) = CAR;
        let arm = self.arm();
        let hold = |stand: &mut Stand, on: Handle<Clutch>, torque: f64| {
            if let Some(c) = stand.line.get_mut(on) {
                let clamp = c.clamp_for(NewtonMeters::new(torque));
                c.set_clamp(clamp);
            }
        };
        hold(&mut self.stand, self.tyres, GRIP * arm);
        let drags = rolls * mass * 9.806_65 + self.pedal.step(self.engine.air.p_intake, car * arm, DT);
        hold(&mut self.stand, self.brakes, drags * arm);
        // The driver's foot, less what the spinning tyres have taken off it, over the idle's own.
        let spin = (output - car).max(0.0) / car.abs().max(8.0);
        let foot = if self.braked || self.pedal.is_keeping() {
            0.0
        } else {
            self.foot * (1.0 - 8.0 * (spin - 0.05)).clamp(0.0, 1.0)
        };
        // Its key off, its throttle falls shut, and the wheels that turn it still suck its manifold empty.
        let idles = self.idle.update(engine, DT);
        let demand = if self.key { idles.max(foot) } else { 0.0 };
        let mut i = Inputs::warm(theta, engine, DT, demand);
        i.fuel_on = self.key && engine < 6_300.0 * RPM && (demand > 0.0 || engine < 1.4 * IDLE);
        i.intake_leak = self.leak;
        let starts = if self.key && engine < STARTER.1 { STARTER.0 } else { 0.0 };
        self.sparks(starts > 0.0);
        let out = self.engine.step(&i);
        let speed = car * arm;
        let belt = self.climate.step(engine, speed, DT);
        self.stand.line.apply(self.crank, out.torque + starts - belt, out.damping + starts / STARTER.1);
        let resists = mass * 9.806_65 * self.hill + 0.5 * 1.2 * area * speed * speed.abs();
        self.stand.line.apply(self.car, -resists * arm, 0.0);
        self.stand.step();
        self.time += DT;
        self.torque += (out.torque - belt - out.damping * engine - self.torque) * DT / 0.05;
        let sped = (self.stand.motion(self.car).1 - car) / DT * arm * mass + resists + drags;
        self.push += (sped - self.push) * DT / 0.1;
    }

    /// What it shows now.
    #[must_use]
    pub fn reading(&self) -> CarReading {
        let rate = |s: Shaft| self.stand.motion(s).1;
        let (output, car) = (rate(self.output), rate(self.car));
        let locked = |lock: Handle<LockUp>| self.stand.line.get(lock).is_some_and(LockUp::holding);
        let (gear, ratio, changing, locked) = match self.fitted {
            Fitted::Automatic { gearbox, lock } => {
                self.stand.line.get(gearbox).map_or((None, 0.0, false, false), |b| {
                    let gear = if let Ratio::Forward(g) = b.gear() { Some(g + 1) } else { None };
                    (gear, b.spec().ratio(b.gear()).unwrap_or(0.0), b.shifting(), locked(lock))
                })
            }
            Fitted::Twin(dct) => self.stand.line.get(dct).map_or((None, 0.0, false, false), |b| {
                (Some(b.gear() + 1), make::TWIN.get(b.gear()).copied().unwrap_or(0.0), b.shifting(), false)
            }),
            Fitted::Belt { belt, lock } => {
                (None, self.stand.line.get(belt).map_or(0.0, Cvt::ratio), false, locked(lock))
            }
        };
        CarReading {
            time: self.time,
            road: car * self.arm() * 3.6,
            hill: self.hill,
            rpm: (rate(self.crank) / RPM, output * ratio / RPM),
            gear,
            ratio,
            changing,
            locked,
            spin: (output - car) / car.abs().max(8.0),
            push: self.push,
            fuel: 1e3 * self.engine.books.fuel,
            parked: self.stand.line.get(self.pawl).is_some_and(ParkingPawl::locked),
            timing: (
                self.engine.cams.is_some_and(|b| b.parted()),
                self.engine.condition(0).is_some_and(|c| c.valves > 0.0),
            ),
            misfires: self.misfires(),
            brakes: self.pedal.reading(),
            climate: self.climate.reading(),
            valves: self.valves(),
        }
    }

    /// Its battery's voltage for the coils, and the share of the sparks that have missed of late.
    fn sparks(&mut self, starting: bool) {
        let Some(l) = &mut self.engine.lighting else { return };
        let [charged, dragged] = BATTERY;
        l.source = Source::Coil { volts: if starting { dragged } else { charged } };
        let (share, seen) = &mut self.missing;
        let [asked, jumped] = l.sparks;
        for k in 0..asked - seen[0] {
            let missed = if k < (asked - seen[0]) - (jumped - seen[1]) { 1.0 } else { 0.0 };
            *share += (missed - *share) / 60.0;
        }
        *seen = l.sparks;
    }

    fn misfires(&self) -> Misfires {
        let plug = self.engine.lighting.as_ref().and_then(|l| l.plugs.first().copied());
        Misfires {
            share: self.missing.0,
            spark: plug.map_or([0.0; 2], |p| p.last),
            gap: plug.map_or(0.0, |p| p.gap),
            wet: plug.map_or(0.0, |p| p.wet),
            leak: self.leak,
            lambda: self.engine.lambda,
            seats: self.engine.condition(0).map_or(0.0, |c| c.seats),
        }
    }

    /// Drives it through a deep puddle: half its plugs' leads are wet through, and its brake discs, however hot; says whether one cracked.
    pub fn puddle(&mut self) -> bool {
        let plugs = self.engine.lighting.iter_mut().flat_map(|l: &mut Lighting| &mut l.plugs);
        for p in plugs.take(2) {
            p.wet = 1.0;
        }
        self.pedal.splash()
    }

    /// Leaves its plugs in for 60 000 km too long, or puts in new ones; says whether they are worn.
    pub fn wear_plugs(&mut self) -> bool {
        let mut worn = false;
        for p in self.engine.lighting.iter_mut().flat_map(|l: &mut Lighting| &mut l.plugs) {
            worn = p.gap < 0.5 * WORN_OUT + 0.4e-3;
            p.gap = if worn { WORN_OUT } else { 0.8e-3 };
        }
        worn
    }

    /// Puts an old head of soft iron on it and drives it 6 000 km at 3,000 rpm on petrol without lead, or that much more on that head; and says how far its seats have gone back, m.
    pub fn soften_seats(&mut self) -> f64 {
        let float = self.engine.spec.float_speed();
        let mut gone = 0.0;
        for k in 0..self.engine.spec.geometry.cylinders {
            if let Some(c) = self.engine.condition_mut(k) {
                c.soft = true;
                c.land(LANDS.0 * RPM, float, LANDS.1);
                gone = c.seats;
            }
        }
        gone
    }

    /// Lets a hose behind its throttle perish, or puts on a new one; says whether it leaks.
    pub fn perish(&mut self) -> bool {
        self.leak = if self.leak > 0.0 { 0.0 } else { PERISHED };
        self.leak > 0.0
    }

    /// Parts its timing belt.
    pub const fn part_belt(&mut self) {
        if let Some(b) = &mut self.engine.cams {
            b.age(1.0);
        }
    }

    /// Puts a new timing belt on, with new valves if `head`.
    pub fn new_belt(&mut self, head: bool) {
        if let Some(b) = &mut self.engine.cams {
            b.renew();
        }
        for k in 0..self.engine.spec.geometry.cylinders {
            if let Some(c) = self.engine.condition_mut(k).filter(|_| head) {
                (c.valves, c.seats, c.soft) = (0.0, 0.0, false);
            }
        }
    }

    /// Runs `seconds` more.
    pub fn run(&mut self, seconds: f64) {
        let end = self.time + seconds;
        while self.time < end - 0.5 * DT {
            self.step();
        }
    }
}

#[cfg(test)]
mod tests;
