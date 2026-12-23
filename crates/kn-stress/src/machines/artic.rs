//! Bench 4's articulated truck (`machines-drivetrain.md` §4.3): 40 t on a 10.4 L six of some 250 kW, through a dry clutch
//! and an automated twelve-speed box: a splitter, three main gears with plain dogs and a range, all three worked by air.
//!
//! The driveline is the crank and flywheel → the clutch → the box's input, its countershafts and the clutch's disc → the box → the
//! truck's mass seen through a 3.08 axle. A small brake stands on the input for the changes up. The ratios are those of the common
//! twelve-speed boxes (15.9 to 1.00); the inertias, the clutch and the brake are **estimates** of the class.
//!
//! `control` changes the gears. Its air bled away, the splitter and the range stay where they are and the truck has three gears
//! left. So it has when its dryer has been spent for weeks and a night at −15 °C has frozen what lay in its valves (`kn_couple_machines::WetAir`). Its clutch brake worn out, each change up waits for the input to slow by itself, and the truck slows with it.

use core::f64::consts::PI;

use kn_couple_machines::WetAir;
use kn_drivetrain::clutch::{Clutch, ClutchSpec, Stribeck};
use kn_drivetrain::gearbox::{CompoundBox, CompoundSpec};
use kn_drivetrain::{Handle, Shaft};
use kn_engine::engine::{Engine, Inputs};
use kn_engine::governor::Governor;
use kn_units::{Kelvin, KilogramMetersSquared, Kilograms, Meters, NewtonMeters, Pascals, RadiansPerSecond, Seconds};

use super::specs::ten_four;
use super::stand::Stand;

mod control;

use control::{Control, IDLE, Lever, RATED, Sensed};
pub use control::{Phase, place};

const DT: f64 = 1.0 / 240.0;
/// The truck's mass, kg, its wheels' radius, m, and its axle's ratio.
const TRUCK: (f64, f64, f64) = (40_000.0, 0.50, 3.08);
/// Its drag area `C_d A`, m², and its rolling resistance's share of its weight.
const DRAG: (f64, f64) = (6.0, 0.006);
/// The brakes' torque at the box's output, N·m: about 0.4 g.
const BRAKES: f64 = 25_000.0;
/// The inertias of the crank with its flywheel and of the box's input, kg·m².
const CRANK: f64 = 4.0;
const INPUT: f64 = 0.45;
/// The clutch brake's torque and what the input's oil and bearings take, N·m.
const STOPS: f64 = 60.0;
const DRAGS: f64 = 8.0;
/// The box's air as it should be, and with its line leaking, Pa.
const AIR: [f64; 2] = [8.5e5, 4.0e5];
/// The share of its valves' passages that ice may leave and their pistons still move (estimate).
const MOVES: f64 = 0.3;
/// A mild day and a frosty night, K, and how long the truck stands out in it, s.
const DAYS: [f64; 2] = [283.15, 258.15];
const NIGHT: f64 = 36_000.0;
/// How long the road's pull is averaged over, s.
const SMOOTH: f64 = 0.5;

/// The box: 15.9 to 1.00 in twelve steps of 1.29.
fn gears() -> CompoundSpec {
    CompoundSpec {
        split: [1.286, 1.0],
        main: vec![2.70, 1.63, 1.0],
        range: [1.0, 4.57],
        dog: RadiansPerSecond::new(4.0),
        lockout: Pascals::new(5.5e5),
    }
}

/// A flat-friction plate of the size that a shaft's brake or clutch needs.
fn plate(runaway: f64) -> ClutchSpec {
    ClutchSpec {
        faces: 2.0,
        outer: Meters::new(0.215),
        inner: Meters::new(0.125),
        friction: Stribeck::flat(0.35),
        runaway: KilogramMetersSquared::new(runaway),
    }
}

/// What the station shows.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ArticReading {
    /// Time, s.
    pub time: f64,
    /// The road speed, km/h, and the hill, a fraction.
    pub road: f64,
    /// The hill.
    pub hill: f64,
    /// The engine's speed, rpm, and torque, N·m, smoothed.
    pub engine: (f64, f64),
    /// The gear it is in or going to, 1 to 12, and what its controller is doing.
    pub gear: usize,
    /// Its controller's phase.
    pub phase: Phase,
    /// How long the last change broke the drive for, s, and how many changes there have been.
    pub change: f64,
    /// The changes so far.
    pub changes: u32,
    /// How many times a dog has been offered at the wrong speed.
    pub clashes: u64,
    /// Whether the box has its air, and whether the clutch brake works.
    pub air: bool,
    /// The clutch brake.
    pub brake: bool,
    /// The ice in the box's valves.
    pub ice: Kilograms,
}

/// The truck.
pub struct Artic {
    stand: Stand,
    engine: Engine,
    crank: Shaft,
    input: Shaft,
    output: Shaft,
    clutch: Handle<Clutch>,
    gears: Handle<CompoundBox>,
    stop: Handle<Clutch>,
    brakes: Handle<Clutch>,
    spec: CompoundSpec,
    control: Control,
    foot: f64,
    hill: f64,
    braked: bool,
    air: bool,
    /// The water in its air, and the frost it stands in, if any.
    wet: WetAir,
    frost: bool,
    stops: bool,
    changes: u32,
    time: f64,
    torque: f64,
    /// What the road takes at the output, N·m, smoothed, and the output's speed at the last step.
    road: f64,
    before: f64,
}

impl Artic {
    /// Its engine, to read.
    #[must_use]
    pub const fn engine(&self) -> &Engine {
        &self.engine
    }

    /// The truck at rest on the flat, its engine idling. `None` if a part cannot be built.
    #[must_use]
    pub fn new() -> Option<Self> {
        let mut stand = Stand::new(DT)?;
        let governor = Governor::placed(IDLE, 0.03, CRANK, 1_400.0, 6.0);
        let engine = Engine::new(ten_four(Some(governor))?, 0.0, 101_325.0, 293.15, 363.15).ok()?;
        let (mass, wheel, axle) = TRUCK;
        let crank = stand.shaft(CRANK, IDLE)?;
        let input = stand.shaft(INPUT, 0.0)?;
        let output = stand.shaft(mass * wheel * wheel / (axle * axle), 0.0)?;
        let c = Clutch::new(&mut stand.line, crank, Some(input), plate(INPUT));
        let clutch = stand.line.add(c);
        let spec = gears();
        let made = CompoundBox::new(&mut stand.line, input, output, spec.clone());
        let gears = stand.line.add(made);
        let mut ground = |shaft: Shaft| {
            let c = Clutch::new(&mut stand.line, shaft, None, plate(0.0));
            stand.line.add(c)
        };
        let (stop, brakes) = (ground(input), ground(output));
        Some(Self {
            stand,
            engine,
            crank,
            input,
            output,
            clutch,
            gears,
            stop,
            brakes,
            spec,
            control: Control::new(),
            foot: 0.0,
            hill: 0.0,
            braked: false,
            air: true,
            wet: WetAir::new(1, None, Kilograms::ZERO),
            frost: false,
            stops: true,
            changes: 0,
            time: 0.0,
            torque: 0.0,
            road: 0.0,
            before: 0.0,
        })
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
        self.hill = hill.clamp(-0.12, 0.12);
    }

    /// Puts the brakes on or lets them go; and says which.
    pub const fn brake(&mut self) -> bool {
        self.braked = !self.braked;
        self.braked
    }

    /// Bleeds the box's air away, or mends its line; and says whether it has air.
    pub const fn bleed(&mut self) -> bool {
        self.air = !self.air;
        self.air
    }

    /// Leaves it out for a frosty night after weeks on a spent dryer, or thaws it out; and says whether it is frozen.
    pub fn freeze(&mut self) -> bool {
        self.frost = !self.frost;
        self.wet.drench();
        self.wet.stand(self.cold(), Seconds::new(NIGHT));
        self.frost
    }

    fn cold(&self) -> Kelvin {
        let [day, night] = DAYS;
        Kelvin::new(if self.frost { night } else { day }).unwrap_or(Kelvin::STANDARD_AMBIENT)
    }

    /// Whether the box's cylinders get their air.
    fn has_air(&self) -> bool {
        self.air && self.wet.clear(0) > MOVES
    }

    /// Wears the clutch brake out, or fits a new one; and says whether it works.
    pub const fn wear_brake(&mut self) -> bool {
        self.stops = !self.stops;
        self.stops
    }

    /// What the road takes at the output: the hill's pull and the air's drag.
    fn resists(&self, turning: f64) -> f64 {
        let (mass, wheel, axle) = TRUCK;
        let speed = turning * wheel / axle;
        (mass * 9.806_65 * self.hill + 0.5 * 1.2 * DRAG.0 * speed * speed.abs()) * wheel / axle
    }

    fn press(&mut self, on: Handle<Clutch>, torque: f64) {
        if let Some(c) = self.stand.line.get_mut(on) {
            let clamp = c.clamp_for(NewtonMeters::new(torque));
            c.set_clamp(clamp);
        }
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let (theta, engine) = self.stand.motion(self.crank);
        let (input, output) = (self.stand.motion(self.input).1, self.stand.motion(self.output).1);
        let (main, sections, ratio) = self
            .stand
            .line
            .get(self.gears)
            .map_or((None, [0, 0], 0.0), |b| (b.main(), b.sections(), b.ratio().unwrap_or(0.0)));
        // The road's pull is what the engine sent there less what sped the truck up.
        let (mass, wheel, axle) = TRUCK;
        let sped = mass * wheel * wheel / (axle * axle) * (output - self.before) / DT;
        self.before = output;
        if self.control.phase == Phase::Driving {
            self.road += (self.torque * ratio - sped - self.road) * DT / SMOOTH;
        }
        let sensed = Sensed { engine, input, output, road: self.road, main, sections, air: self.has_air() };
        let was = self.control.phase;
        let foot = if self.braked { 0.0 } else { self.foot };
        let orders = self.control.step(foot, &self.spec, &sensed, DT);
        if was == Phase::Closing && self.control.phase == Phase::Driving {
            self.changes += 1;
        }
        let air = self.has_air();
        if let Some(b) = self.stand.line.get_mut(self.gears) {
            b.set_air(Pascals::new(if air { AIR[0] } else { AIR[1] }));
            if orders.lever != Lever::Stay {
                let (split, main, range) = place(self.control.gear);
                b.preselect_split(split);
                b.preselect_range(range);
                b.select((orders.lever == Lever::In).then_some(main));
            }
        }
        self.press(self.clutch, orders.clutch);
        self.press(self.stop, DRAGS + if self.stops { STOPS * orders.brake } else { 0.0 });
        let rolling = DRAG.1 * mass * 9.806_65 * wheel / axle;
        self.press(self.brakes, rolling + if self.braked { BRAKES } else { 0.0 });

        if let Some(g) = self.engine.governor.as_mut() {
            g.setpoint = orders.speed.clamp(IDLE, RATED);
        }
        let out = self.engine.step(&Inputs::warm(theta, engine, DT, 1.0));
        self.stand.line.apply(self.crank, out.torque, out.damping);
        self.stand.line.apply(self.output, -self.resists(output), 0.0);
        self.stand.step();
        self.time += DT;
        self.torque += (out.torque - out.damping * engine - self.torque) * DT / 0.1;
    }

    /// What it shows now.
    #[must_use]
    pub fn reading(&self) -> ArticReading {
        let rate = |s: Shaft| self.stand.motion(s).1;
        let (_, wheel, axle) = TRUCK;
        ArticReading {
            time: self.time,
            road: rate(self.output) * wheel / axle * 3.6,
            hill: self.hill,
            engine: (rate(self.crank) * 30.0 / PI, self.torque),
            gear: self.control.gear + 1,
            phase: self.control.phase,
            change: self.control.last,
            changes: self.changes,
            clashes: self.stand.line.get(self.gears).map_or(0, CompoundBox::clashes),
            air: self.has_air(),
            brake: self.stops,
            ice: self.wet.ice(0),
        }
    }

    /// Its box, to draw it: its make, and which of its splitter's ratios, its main gears and its range's are in.
    #[must_use]
    pub fn gearbox(&self) -> (&CompoundSpec, [usize; 2], Option<usize>) {
        let now = self.stand.line.get(self.gears);
        (&self.spec, now.map_or([0; 2], CompoundBox::sections), now.and_then(CompoundBox::main))
    }

    /// The box's input's and output's speeds, rpm.
    #[must_use]
    pub fn turning(&self) -> (f64, f64) {
        let rpm = |s: Shaft| self.stand.motion(s).1 * 30.0 / PI;
        (rpm(self.input), rpm(self.output))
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
