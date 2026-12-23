//! Bench 4's scooter: a 150 cm³ single, a rubber belt that shifts itself ([`kn_drivetrain::variator`]), shoes that fly out against a drum, a final gear and a
//! rider on a road that can climb.
//!
//! - **It has one hand's control,** its throttle. Its rollers, its back spring and its cam choose the gear: it pulls away at some 5,000 r/min in its lowest,
//!   holds its engine near its most power while it gains speed, and settles to half of that at a cruise.
//! - **A hill** loads the cam, and it shifts down by itself.
//! - **What goes wrong:** heavy rollers shift up too soon and it is slow off the line; a tired spring lets its belt slip and burn; water in its case makes it slip
//!   until it has run dry; a worn belt never reaches its top gear; and one worn through parts, with the engine running free. A rusted throttle cable
//!   ([`kn_drivetrain::cable`]) does not come back when it is let go; a frozen brake cable takes nobody's hand; a frayed one parts at the first hard stop.
//! - **Ice in its carburettor** ([`Carburettor`]): the petrol that evaporates at its throttle plate chills it 24 K below the air, so on a cool damp day,
//!   cruising at a part throttle, the air's moisture freezes there and closes the throat. The engine then loses its speed, the rider opens the grip to
//!   hold it, and that only lets more air through a smaller gap until it dies. The winter flap, which takes its air off the cylinder's shroud 50 K warmer,
//!   is what stops it, and that is what such a flap is for.

use core::f64::consts::PI;

use kn_couple_machines::{Carburettor, IntakeAir};
use kn_drivetrain::cable::{CableSpec, ControlCable, Returns};
use kn_drivetrain::chain::Loaded;
use kn_drivetrain::variator::{Shoes, Variator, VariatorSpec};
use kn_engine::air::AirPath;
use kn_engine::combustion::Timing;
use kn_engine::engine::{Engine, EngineSpec, Injection, Inputs, Spark, Thermal};
use kn_engine::friction::{ChenFlynn, OilGrade, OilPump};
use kn_engine::spec::{Cycle, Fuel, Geometry, Layout};
use kn_units::{Kelvin, KilogramMetersSquared, Kilograms, KilogramsPerCubicMeter, Meters, NewtonMeters, Newtons};
use kn_units::{Pascals, RadiansPerSecond, Seconds};

const DT: f64 = 1.0 / 240.0;
const G: f64 = 9.806_65;
/// A mild day's air, K.
const AIR: f64 = 293.15;
/// The crank's turning mass with its flywheel and its front pulley, and the back pulley's with its shoes, kg·m².
const CRANK: f64 = 0.0042;
const BACK: f64 = 0.0050;
/// The final gear, what that passes on, the wheel's radius, m, and scooter and rider, kg.
const FINAL: (f64, f64) = (8.6, 0.95);
const WHEEL: f64 = 0.215;
const MASS: f64 = 190.0;
/// Its rolling drag, a share of its weight, and half the air's density by its area and drag, kg/m.
const ROLLS: f64 = 0.015;
const DRAGS: f64 = 0.36;
/// The speed its starter brings the crank to, rad/s, and what it loses a rad/s at the crank, N·m·s (estimates).
const STARTER: (f64, f64) = (900.0 * PI / 30.0, 0.5);
/// Where its ignition cuts out, rad/s.
const LIMIT: f64 = 9_500.0 * PI / 30.0;
/// What a hand puts on its brake's cable, N, and the brakes' force on the road for each newton that the cable's far end pulls with (estimates).
const HAND: f64 = 750.0;
const BRAKES: f64 = 1.65;
/// Its brake's return spring and its shoes' give; its throttle's spring; and how far that is drawn, m.
const SHOES: Returns = Returns { rest: Newtons::new(25.0), rate: 4e4 };
const SLIDE: (Returns, f64) = (Returns { rest: Newtons::new(12.0), rate: 500.0 }, 0.022);
/// The share of its brake cable's strands that a fray leaves.
const FRAYED: f64 = 0.24;
/// The rollers it can be given, kg together.
const ROLLERS: [f64; 3] = [0.051, 0.066, 0.090];
/// A tired spring's push, N, and rate, N/m; and a press's wear of the belt, m.
const TIRED: (f64, f64) = (230.0, 12e3);
const WORN: f64 = 0.75e-3;

/// An air-cooled 150 cm³ petrol single, 57.4 by 57.8 mm at 9.2:1 (the class of GY6 engines: 6.5 kW at 7,500 r/min, 9.5 N·m at 6,000).
fn spec() -> Option<EngineSpec> {
    let geometry =
        Geometry::new(Meters::new(0.0574), Meters::new(0.0578), Meters::new(0.104), 9.2, 1, Cycle::FourStroke).ok()?;
    Some(EngineSpec {
        geometry,
        layout: Layout::Inline,
        fuel: Fuel::petrol(91.0),
        timing: Timing::four_stroke(),
        air: AirPath {
            filter: 0.0,
            blower: None,
            turbo: None,
            intercooler: 0.0,
            intercooler_loss: 0.0,
            throttle: 0.95e-4,
            idle: 2.6e-6,
            egr: 0.0,
            egr_cooler: 0.0,
            boost_volume: 0.2e-3,
            intake_volume: 0.2e-3,
            exhaust_volume: 0.2e-3,
            tailpipe: 0.5e-3,
        },
        breathing: 0.72,
        tuning: None,
        friction: ChenFlynn::petrol().at_bore(0.0574),
        oil: OilGrade::sae_15w40(),
        pump: OilPump::sized(2.0e5, 300.0, 3.0e5),
        reciprocating: 0.20,
        balance_shafts: false,
        inertia: CRANK,
        leak: 2e-6,
        injection: Injection::common_rail(0.0),
        spark: Spark { knock_control: false, lambda: 0.88, duration: 60.0 * PI / 180.0, ..Spark::typical(28.0) },
        boost: None,
        thermal: Thermal { capacity: 1500.0, coolant: 295.0, oil: 45.0, friction_to_coolant: 0.5 },
        governor: None,
    })
}

/// Its carburettor's throat, m, and the day it is ridden on: the air's temperature, °C, and its humidity.
const THROAT: f64 = 0.024;
const DAY: (f64, f64) = (25.0, 0.2);
/// The day the ice comes on: cool and damp, which is the worst of it.
const DAMP: (f64, f64) = (12.0, 0.95);

/// What the bench shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ScooterReading {
    /// Time, s.
    pub time: f64,
    /// Its engine's speed, r/min, and torque, N·m, smoothed over a few of its strokes.
    pub engine: (f64, f64),
    /// Its belt's ratio, what it pulls, N, the share of what it could, and whether it slips; those smoothed too.
    pub belt: (f64, f64, f64, bool),
    /// Its belt's temperature, °C, the width it has lost, mm, how glazed it is, and how wet.
    pub rubber: (f64, f64, f64, f64),
    /// The back pulley's speed and its wheel's, r/min, and whether its shoes hold.
    pub shoes: (f64, f64, bool),
    /// How far its throttle really stands open, the brakes' force, N, and whether their cable has parted.
    pub cables: (f64, f64, bool),
    /// Its speed, m/s, and how far it has gone, m.
    pub road: (f64, f64),
    /// The ice in its carburettor, g, the share of its throat still clear, and the throttle plate's own temperature, °C.
    pub ice: (f64, f64, f64),
    /// The day: the air's temperature, °C, its humidity, and whether the winter flap is open.
    pub day: (f64, f64, bool),
}

/// The scooter.
pub struct Scooter {
    engine: Engine,
    /// Its carburettor, the day's air, and whether the winter flap feeds it warm air off the cylinder.
    carb: Carburettor,
    day: (f64, f64),
    flap: bool,
    belt: Variator,
    shoes: Shoes,
    /// How far its belt has gone round, m.
    gone: f64,
    /// Its crank's angle; its crank's and back pulley's rates, rad/s; its speed, m/s.
    angle: f64,
    rates: [f64; 2],
    speed: f64,
    holds: bool,
    lit: bool,
    starts: f64,
    /// How far the grip is turned, whether the brake is pulled, and their cables.
    grip: f64,
    brakes: bool,
    cables: [ControlCable; 2],
    grade: f64,
    fitted: usize,
    tired: bool,
    reading: ScooterReading,
}

impl Scooter {
    /// The radii its belt runs on, front and back, their pulleys' distance, how far the belt has gone round, and its wheel's radius, m.
    #[must_use]
    pub fn train(&self) -> ([f64; 2], f64, f64, f64) {
        (self.belt.radii().map(Meters::value), self.belt.spec.centres.value(), self.gone, WHEEL)
    }

    /// Its engine, to read.
    #[must_use]
    pub const fn engine(&self) -> &Engine {
        &self.engine
    }

    /// It standing on the flat, its engine off and warm. `None` if its engine cannot be built.
    #[must_use]
    pub fn new() -> Option<Self> {
        Some(Self {
            engine: Engine::new(spec()?, 0.4, 101_325.0, AIR, 380.0).ok()?,
            carb: Carburettor::new(Meters::new(THROAT)),
            day: DAY,
            flap: false,
            belt: Variator::new(VariatorSpec::SCOOTER, Kelvin::new(AIR)?),
            shoes: Shoes::SCOOTER,
            gone: 0.0,
            angle: 0.4,
            rates: [0.0; 2],
            speed: 0.0,
            holds: false,
            lit: false,
            starts: 0.0,
            grip: 0.0,
            brakes: false,
            cables: [ControlCable::new(CableSpec::THROTTLE), ControlCable::new(CableSpec::BRAKE)],
            grade: 0.0,
            fitted: 1,
            tired: false,
            reading: ScooterReading::default(),
        })
    }

    /// Rides it on a cool damp day, the worst for ice, or back on the fair one.
    pub fn damp_day(&mut self) {
        self.day = if self.day == DAY { DAMP } else { DAY };
        self.carb = Carburettor::new(Meters::new(THROAT));
    }

    /// Opens the winter flap, which feeds it air off the cylinder's shroud, or shuts it.
    pub fn winter_flap(&mut self) {
        self.flap = !self.flap;
    }

    /// The air the day gives its carburettor.
    fn air(&self) -> IntakeAir {
        let (celsius, humidity) = self.day;
        let temperature = Kelvin::from_celsius(celsius).unwrap_or(Kelvin::STANDARD_AMBIENT);
        let pressure = Pascals::new(101_325.0);
        let moist = kn_atmo::moist_air(temperature, pressure, humidity);
        IntakeAir {
            static_pressure: pressure,
            pressure,
            temperature,
            density: moist.density,
            humidity,
            vapour: moist.vapour_pressure.value() / pressure.value(),
            inflow: 0.0,
            water: KilogramsPerCubicMeter::new(0.0),
        }
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> ScooterReading {
        self.reading
    }

    /// Starts its engine, or stops it; says whether it is switched on.
    pub const fn start(&mut self) -> bool {
        self.lit = !self.lit;
        self.starts = if self.lit { 1.0 } else { 0.0 };
        self.lit
    }

    /// Turns its grip `more`, and gives how far it is turned.
    pub fn open(&mut self, more: f64) -> f64 {
        self.grip = (self.grip + more).clamp(0.0, 1.0);
        self.grip
    }

    /// Pulls its brakes or lets them go; says whether they are pulled.
    pub const fn brake(&mut self) -> bool {
        self.brakes = !self.brakes;
        self.brakes
    }

    /// Leaves its cables out until they rust, or fits new ones; says whether they are rusted.
    pub fn rust(&mut self) -> bool {
        let rusts = self.cables.iter().all(|c| c.rust < 0.5);
        for c in &mut self.cables {
            if rusts {
                c.rust = 1.0;
            } else {
                *c = ControlCable::new(c.spec);
            }
        }
        rusts
    }

    /// A wet night's frost locks its brake cable.
    pub const fn freeze(&mut self) {
        let [_, brake] = &mut self.cables;
        brake.frozen = true;
    }

    /// Frays its brake cable at its lever.
    pub const fn fray(&mut self) {
        let [_, brake] = &mut self.cables;
        brake.strands = FRAYED;
    }

    /// Makes the road climb `more`, a share, to 24 %; gives how much it climbs.
    pub fn tilt(&mut self, more: f64) -> f64 {
        self.grade = (self.grade + more).clamp(-0.12, 0.24);
        self.grade
    }

    /// Fits its next rollers, light, right and heavy, and gives their mass together, kg.
    pub fn next_rollers(&mut self) -> f64 {
        self.fitted = (self.fitted + 1) % ROLLERS.len();
        let mass = ROLLERS.get(self.fitted).copied().unwrap_or(ROLLERS[1]);
        self.belt.spec.rollers = Kilograms::new(mass);
        mass
    }

    /// Tires its back spring, or puts a new one in; says whether it is tired.
    pub fn tire(&mut self) -> bool {
        self.tired = !self.tired;
        self.belt.spec.spring =
            if self.tired { (Newtons::new(TIRED.0), TIRED.1) } else { VariatorSpec::SCOOTER.spring };
        self.tired
    }

    /// Rides it through a ford: its case fills.
    pub const fn ford(&mut self) {
        self.belt.wet = 1.0;
    }

    /// Wears its belt 0.75 mm narrower.
    pub fn wear(&mut self) {
        self.belt.wear(Meters::new(WORN));
    }

    /// Puts a new belt on.
    pub fn renew(&mut self) {
        self.belt.renew();
    }

    /// Whether its belt has parted.
    #[must_use]
    pub fn parted(&self) -> bool {
        self.belt.parted()
    }

    /// The force that holds it back on the road, N, and what that gains a m/s.
    fn held_back(&self) -> (f64, f64) {
        let v = self.speed;
        let near = v.abs().max(0.05);
        let rubs = ROLLS * MASS * G + self.reading.cables.1;
        let climbs = MASS * G * self.grade / libm::sqrt(1.0 + self.grade * self.grade);
        (climbs + rubs * v / near + DRAGS * v * v.abs(), rubs / near + 2.0 * DRAGS * v.abs())
    }

    /// Its hands' cables: how far the throttle opens, and what its brakes hold with, N.
    fn handle(&mut self) {
        let [throttle, brake] = &mut self.cables;
        let (spring, way) = SLIDE;
        let turned = Meters::new(self.grip * (way + 1.5 * throttle.spec.slack.value()));
        let open = (throttle.draw(turned, spring).value() / way).min(1.0);
        let pull = Newtons::new(if self.brakes { HAND } else { 0.0 });
        let shoes = brake.haul(pull, SHOES).value() * SHOES.rate;
        self.reading.cables = (open, BRAKES * shoes, brake.snapped());
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        self.handle();
        let crank = self.rates[0];
        let mut i = Inputs {
            t_ambient: AIR,
            fuel_on: self.lit && crank < LIMIT,
            ..Inputs::warm(self.angle, crank, DT, self.reading.cables.0)
        };
        // Its carburettor takes the day's air, ices or clears, and closes its own throat as it does.
        let air = self.air();
        let heat = if self.flap { 1.0 } else { 0.0 };
        self.carb.breathe(&air, &self.engine, heat, &mut i);
        let out = self.engine.step(&i);
        let starts = if self.starts > 0.0 && crank < STARTER.0 { STARTER.1 } else { 0.0 };
        self.starts -= DT;
        let front = Loaded {
            inertia: KilogramMetersSquared::new(CRANK),
            torque: NewtonMeters::new(out.torque - out.damping * crank + starts * (STARTER.0 - crank)),
            damping: out.damping + starts,
        };
        // Its shoes hold the back pulley to its wheel through the final gear, or rub.
        let (gear, passes) = FINAL;
        let arm = WHEEL / gear;
        let (force, slope) = self.held_back();
        let drum = self.speed / arm;
        let most = self.shoes.holds(RadiansPerSecond::new(self.rates[1])).value();
        let slip = self.rates[1] - drum;
        let rubs = most * if slip < 0.0 { -1.0 } else { 1.0 };
        let (inertia, torque, damping) = if self.holds {
            (BACK + MASS * arm * arm / passes, -force * arm / passes, slope * arm * arm / passes)
        } else {
            (BACK, -rubs, 0.0)
        };
        let back = Loaded { inertia: KilogramMetersSquared::new(inertia), torque: NewtonMeters::new(torque), damping };
        let air = Kelvin::new(AIR).unwrap_or(Kelvin::STANDARD_AMBIENT);
        let before = self.rates[1];
        self.rates = self
            .belt
            .step(self.rates.map(RadiansPerSecond::new), [front, back], air, Seconds::new(DT))
            .map(RadiansPerSecond::value);
        if !self.lit && self.rates[0].abs() < 1.0 {
            self.rates[0] = 0.0;
        }
        if self.holds {
            let carries = (MASS * arm * arm / passes) * (self.rates[1] - before) / DT + force * arm / passes;
            self.speed = self.rates[1] * arm;
            self.holds = carries.abs() < most;
        } else {
            let was = self.speed;
            self.speed =
                (self.speed + DT * (rubs * passes / arm - force + slope * was) / MASS) / (1.0 + DT * slope / MASS);
            let now = self.rates[1] - self.speed / arm;
            if now * slip < 0.0 || (slip == 0.0 && most > 0.0) {
                self.holds = most > 0.0;
                self.rates[1] = self.speed / arm;
            }
        }
        self.angle += DT * self.rates[0];
        self.read(out.torque);
    }

    fn read(&mut self, torque: f64) {
        let ice = self.iced();
        let day = (self.day.0, self.day.1, self.flap);
        let (pull, share) = self.belt.pull();
        let (worn, glazed, celsius) = self.belt.belt();
        let r = &mut self.reading;
        let rpm = |w: f64| w * 30.0 / PI;
        let a = DT / 0.1;
        r.time += DT;
        r.engine.0 += a * (rpm(self.rates[0]) - r.engine.0);
        r.engine.1 += a * (torque - r.engine.1);
        r.belt = (
            self.belt.ratio(),
            r.belt.1 + a * (pull.value() - r.belt.1),
            r.belt.2 + a * (share - r.belt.2),
            self.belt.slips(),
        );
        r.rubber = (celsius, 1e3 * worn.value(), glazed, self.belt.wet);
        r.shoes = (rpm(self.rates[1]), rpm(self.speed / WHEEL), self.holds);
        self.gone += DT * self.rates[1] * self.belt.radii()[1].value();
        r.road = (self.speed, r.road.1 + DT * self.speed);
        r.ice = (ice.0, self.carb.clear(r.cables.0), ice.1);
        r.day = day;
    }

    /// The ice in its carburettor, g, and the throttle plate's own temperature, °C.
    fn iced(&self) -> (f64, f64) {
        let air = self.air();
        let warmed = Kelvin::new(air.temperature.value() + if self.flap { 50.0 } else { 0.0 });
        let plate = warmed.map_or(air.temperature, |w| {
            Carburettor::plate(
                w,
                air.pressure,
                Pascals::new(self.engine.air.p_intake),
                self.engine.lambda,
                self.engine.spec.fuel.stoich,
            )
        });
        (1e3 * self.carb.ice.value(), plate.to_celsius())
    }

    /// Runs `seconds` more.
    pub fn run(&mut self, seconds: f64) {
        let end = self.reading.time + seconds;
        while self.reading.time < end - 0.5 * DT {
            self.step();
        }
    }
}

#[cfg(test)]
mod tests;
