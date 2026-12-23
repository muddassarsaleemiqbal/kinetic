//! Bench 4's truck (plan 1.19): MECH-05's 4.5 L diesel on its all-speed governor drives a 7.5 t truck through a dry
//! clutch ([`kn_couple_machines::DryClutch`]) and a five-speed synchromesh box with teeth that break, up a hill.
//!
//! The driveline is the crank (3 kg·m²) → a 330 mm organic clutch → its disc (0.03 kg·m²) and two-stage hub damper → the
//! box's input and gears (0.035 kg·m²) → the box → its prop shaft → the truck's mass at its driven wheels seen through a 4.1
//! axle, 71 kg·m². The hill's pull, the rolling resistance and the air's drag act there, and the brakes hold it. The
//! truck, its box's ratios and its teeth are **estimates** of the class.
//!
//! The prop shaft is in two halves on a centre bearing. With the bearing torn out it is one long shaft with a loose joint
//! in its middle, whose critical speed the truck meets at some 80 km/h: it shakes, and then it tears itself off.
//!
//! Down a hill its driver can hold a speed on the brakes, which heat, fade and boil their fluid (`descent`), or leave
//! that to a retarder, an eddy-current one or an oil one that heats the engine's water, or to the engine's own brakes. The engine lives on its own circuits ([`EngineRoom`]).
//!
//! Its mirror shakes on its arm in the wind and by what the driveline does to the truck: at some 65 km/h one can hardly see in it, and with its clamps
//! loose at some 45 ([`kn_couple_machines::Mirror`]).
//!
//! Its gearbox and its axle turn in oil that drags by its speed and by how cold it is (`oils`).
//!
//! A driver works it: a gear change is the pedal down, the lever through neutral, the ring's work, and the pedal up
//! again, slow through the bite. Asked to, the same driver rides the clutch on the hill, or rams a gear in past its ring.

use core::f64::consts::PI;

use kn_couple_machines::{ClutchState, DryClutch, DryClutchSpec, EngineRoom, Mirror, Surroundings};
use kn_drivetrain::clutch::{Clutch, ClutchSpec, Cover, Cushion, Diaphragm, Release, ShearBolt, Stribeck};
use kn_drivetrain::gearbox::{BoxStrength, GearTeeth, Synchro, SynchroBox, SynchroSpec, Tooth};
use kn_drivetrain::retarder::Retarder;
use kn_drivetrain::shaft::{HubDamper, HubStage, ShaftTube, Whirl, Whirling};
use kn_drivetrain::{Handle, Shaft};
use kn_engine::engine::{Engine, Inputs, Outputs};
use kn_engine::governor::Governor;
use kn_math::DVec3;
use kn_net_fluid::DIESEL;
use kn_storage::tank::{Shape, Tank, TankSpec};
use kn_units::{
    CubicMeters, KilogramsPerSecond, MetersPerSecond, MetersPerSecondSquared, Pascals, Radians, RadiansPerSecond,
    Seconds,
};
use kn_units::{Joules, Kelvin, KilogramMetersSquared, Meters, NewtonMeters, NewtonMetersPerRadian, Newtons};
use kn_wear::Clutch as Facing;

use super::specs::four_five;
use super::stand::Stand;

mod crank_seal;
mod descent;
mod driver;
mod oils;
mod release;
mod wiring;

use crank_seal::CrankSeal;
use descent::Descent;
pub use descent::Slower;
use driver::Driver;
pub use oils::Inside;
use oils::Oils;
use release::{ClutchRelease, heavy};
use wiring::Wiring;
pub use wiring::WiringReading;

const DT: f64 = 1.0 / 240.0;
/// The gears' ratios, reverse last.
pub const GEARS: [f64; 6] = [6.7, 3.8, 2.3, 1.48, 1.0, -6.3];
/// The gears' names.
pub const NAMES: [&str; 6] = ["1st", "2nd", "3rd", "4th", "5th", "reverse"];
/// The truck's mass, kg, its wheels' radius, m, and its axle's ratio.
const TRUCK: (f64, f64, f64) = (7500.0, 0.40, 4.1);
/// Its drag area `C_d A`, m², and the rolling resistance's share of its weight.
const DRAG: (f64, f64) = (4.5, 0.010);
/// The governed speeds at a shut and a floored accelerator, rpm.
const SPEEDS: (f64, f64) = (750.0, 2400.0);
/// The brakes' torque at the box's output, N·m: about 0.5 g.
const BRAKES: f64 = 3500.0;
/// The air its engine draws at its rating, kg/s, and that speed, rad/s; the fuel in its 120 L tank, m³.
const RATING: (f64, f64) = (0.17, 230.0);
const FUEL: f64 = 0.09;
/// The bell housing's air, °C.
const HOUSING: f64 = 40.0;
/// How long it runs from one launch to the next, h (a town delivery's five minutes).
const BETWEEN: f64 = 0.08;
/// The gearbox's and the axle's oils as it is found, warm from the road, and after a night of hard frost, °C.
const OILS: f64 = 60.0;
const FROST: f64 = -25.0;
/// The starter at the crank: its stall torque, N·m, its free speed, rad/s, and where it lets go, rad/s.
const STARTER: (f64, f64, f64) = (450.0, 30.0, 45.0);
/// The engine torque filter's time constant, s.
const SMOOTH: f64 = 0.25;

/// The truck's clutch: a 330 × 210 mm organic disc under a plain diaphragm cover on a hydraulic release (a truck's
/// class; the cover's spring an **estimate** that clamps at 11.3 kN, for some 900 N·m).
#[must_use]
pub fn clutch() -> DryClutchSpec {
    let spring = Diaphragm {
        cone: Meters::new(7.3e-3),
        thickness: Meters::new(4.0e-3),
        outer: Meters::new(0.180),
        inner: Meters::new(0.142),
        load: Meters::new(0.178),
        pivot: Meters::new(0.145),
        modulus: Pascals::new(206e9),
    };
    let set = Meters::new(5.6e-3);
    let cushion = Cushion { travel: Meters::new(1.0e-3), load: Newtons::new(11e3) };
    let release = Release::Hydraulic;
    DryClutchSpec {
        cover: Cover { spring, set, cushion, fingers: 4.0, adjusts: Meters::ZERO, release },
        facing: Facing::organic(Meters::new(0.165), Meters::new(0.105), spring.force(set)),
        plate: Meters::new(0.015),
        flywheel: Meters::new(0.030),
    }
}

/// The box's teeth and rings: countershaft pinions of module 3.5 mm behind a 1.8:1 constant-mesh pair, the direct
/// fifth none; its rings good for a hundred thousand easy changes or some hundreds of hard ones.
fn strength() -> BoxStrength {
    let gear = |teeth: f64, width: f64| {
        let tooth = Tooth::carburised(teeth, Meters::new(3.5e-3), Meters::new(width));
        Some(GearTeeth { tooth, step: 1.8 })
    };
    BoxStrength {
        gears: vec![
            gear(14.0, 0.036),
            gear(20.0, 0.030),
            gear(26.0, 0.028),
            gear(33.0, 0.026),
            None,
            gear(14.0, 0.034),
        ],
        input: NewtonMetersPerRadian::new(6.0e4),
        output: NewtonMetersPerRadian::new(2.0e4),
        inertia: KilogramMetersSquared::new(0.035),
        ring: Joules::new(2e6),
    }
}

/// Its disc's inertia, kg·m².
const DISC: f64 = 0.03;

/// Its disc's hub damper (**estimates** of the class): 30 N·m/rad for 10° either way, 2,500 N·m/rad on to its stop at 33°.
fn hub() -> [HubStage; 2] {
    let stage = |stiffness: f64, until: f64, friction: f64| HubStage {
        stiffness: NewtonMetersPerRadian::new(stiffness),
        until: Radians::new(until),
        friction: NewtonMeters::new(friction),
    };
    [stage(30.0, 0.17, 1.0), stage(2_500.0, 0.58, 20.0)]
}

/// Its prop shaft, 90 by 84 mm of S355 and 2.6 m from box to axle, held at its middle by its bearing or not. Loose, its
/// middle joint hangs a millimetre off its axis (an **estimate**).
fn prop(held: bool) -> ShaftTube {
    let tube = |length: f64| ShaftTube::s355(Meters::new(0.090), Meters::new(0.084), Meters::new(length));
    if held { tube(1.3) } else { ShaftTube { unbalance: Meters::new(1e-3), ..tube(2.6) } }
}

/// The engine's circuits, primed at `idle` rad/s, with a 120 L tank on the chassis.
fn room(engine: &Engine, idle: f64) -> Option<EngineRoom> {
    let tank = TankSpec {
        shape: Shape::Box,
        size: DVec3::new(0.6, 0.45, 0.45),
        density: DIESEL.density.value(),
        baffles: 1,
        walls: 0,
        pickup: DVec3::new(0.0, -0.2, 0.0),
    };
    let rating = (KilogramsPerSecond::new(RATING.0), RadiansPerSecond::new(RATING.1));
    let tank = Tank::new(tank, CubicMeters::new(FUEL));
    let mut room = EngineRoom::diesel(engine, rating, tank, Kelvin::from_celsius(88.0)?)?;
    room.prime(engine, idle);
    Some(room)
}

/// What the station shows.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TruckReading {
    /// Time, s.
    pub time: f64,
    /// The engine's speed, rpm.
    pub engine_rpm: f64,
    /// The engine's brake torque, N·m, smoothed over its firing pulses.
    pub engine_torque: f64,
    /// The road speed, km/h.
    pub road: f64,
    /// The box's output speed, rpm.
    pub output_rpm: f64,
    /// The clutch pedal, 0 up to 1 on the floor.
    pub pedal: f64,
    /// The foot's push on it, N, the air behind its servo, bar, and whether it has one.
    pub leg: (f64, f64, bool),
    /// The clutch's slip, rpm.
    pub slip: f64,
    /// The torque it carries, N·m, smoothed over the firing pulses.
    pub torque: f64,
    /// The clamp on its disc, N, and the torque it would hold with the pedal up, N·m.
    pub clamp: f64,
    /// The torque it holds.
    pub holds: f64,
    /// Its hotter face, °C.
    pub face: f64,
    /// Each facing's wear, m.
    pub worn: f64,
    /// How it stands.
    pub state: ClutchState,
    /// Where the box stands, and whether the gear it is in has lost its teeth.
    pub gear: Synchro,
    /// Whether that gear's teeth are off.
    pub broken: bool,
    /// The share of that gear's faces that is pits, 0 to 1: a failed one's is [`kn_drivetrain::gearbox::PITTED`].
    pub pitted: f64,
    /// The input torque of the last sleeve to clash home, N·m.
    pub clash: f64,
    /// Whether the driver is riding the clutch.
    pub riding: bool,
    /// The twist in the disc's hub damper, rad.
    pub hub: f64,
    /// The hill, a fraction.
    pub hill: f64,
    /// Whether the brakes are on.
    pub braked: bool,
    /// Whether the engine has stalled.
    pub stalled: bool,
    /// Whether the prop shaft's centre bearing holds it, how far it bows, m, and how it stands.
    pub bearing: bool,
    /// Its bow.
    pub bow: f64,
    /// Its state.
    pub prop: Whirling,
    /// The speed its driver holds down the hill, km/h, and how much of the brakes that asks for, 0 to 1.
    pub held: Option<f64>,
    /// What it asks for.
    pub foot: f64,
    /// Its discs', its brake fluid's and its retarder's temperatures, °C, and whether the fluid has boiled.
    pub brakes: [f64; 3],
    /// The fluid's vapour has the pedal on the floor.
    pub boiled: bool,
    /// Its retarder's torque, N·m.
    pub retarded: f64,
    /// The retarder switched on, if any, and the engine's water, °C.
    pub slower: Option<Slower>,
    /// The pressure in its engine's exhaust manifold, Pa.
    pub exhaust: f64,
    /// The water.
    pub water: f64,
    /// Whether its crankshaft's rear seal is torn, what has got by it, L, and how wet the clutch's facings are, 0 to 1.
    pub crank_seal: (bool, f64, f64),
    /// The gearbox's and the axle's oils, °C, what each drags its shaft by, N·m, and how full the box is.
    pub oils: ([f64; 2], [f64; 2], f64),
    /// What gets by the gearbox's output seal, L/min.
    pub seeps: f64,
    /// Its 24 V wiring.
    pub wiring: WiringReading,
    /// How its gearbox is inside.
    pub inside: Inside,
    /// How far its mirror's image is smeared, mrad, how far the glass has turned back, rad, and whether its clamps are loose.
    pub mirror: (f64, f64, bool),
}

/// The truck station.
pub struct TruckRig {
    stand: Stand,
    engine: Engine,
    room: EngineRoom,
    crank: Shaft,
    disc: Shaft,
    output: Shaft,
    /// The truck's mass, behind the prop shaft.
    wheels: Shaft,
    joint: Handle<ShearBolt>,
    whirl: Whirl,
    bearing: bool,
    prop: Whirling,
    hub: Handle<HubDamper>,
    clutch: Handle<Clutch>,
    dry: DryClutch,
    gears: Handle<SynchroBox>,
    brakes: Handle<Clutch>,
    retarder: Handle<Retarder>,
    descent: Descent,
    wiring: Wiring,
    release: ClutchRelease,
    oils: Oils,
    crank_seal: CrankSeal,
    driver: Driver,
    hill: f64,
    braked: bool,
    cranking: bool,
    time: f64,
    torque: f64,
    carried: f64,
    mirror: Mirror,
}

impl TruckRig {
    /// Its engine, to read.
    #[must_use]
    pub const fn engine(&self) -> &Engine {
        &self.engine
    }

    /// The truck at rest in neutral on the flat, its brakes on and its engine idling. `None` if a part cannot be built.
    #[must_use]
    pub fn new() -> Option<Self> {
        let mut stand = Stand::new(DT)?;
        let idle = SPEEDS.0 * PI / 30.0;
        let governor = Governor::placed(idle, 0.05, 3.0, 600.0, 6.0);
        let mut engine = Engine::new(four_five(Some(governor))?, 0.0, 101_325.0, 293.15, 363.15).ok()?;
        engine.fit_brakes();
        let room = room(&engine, idle)?;
        let (mass, wheel, axle) = TRUCK;
        let crank = stand.shaft(3.0, idle)?;
        let (disc, input) = (stand.shaft(DISC, 0.0)?, stand.shaft(strength().inertia.value(), 0.0)?);
        let output = stand.shaft(0.05, 0.0)?;
        let wheels = stand.shaft(mass * wheel * wheel / (axle * axle), 0.0)?;
        let joint = ShearBolt::rated(&mut stand.line, (output, wheels), prop(true).breaks());
        let joint = stand.line.add(joint);
        let spec = clutch();
        let make = ClutchSpec {
            faces: spec.facing.faces,
            outer: spec.facing.outer,
            inner: spec.facing.inner,
            friction: Stribeck::organic(spec.facing.friction, 0.93 * spec.facing.friction),
            runaway: KilogramMetersSquared::new(DISC),
        };
        let c = Clutch::new(&mut stand.line, crank, Some(disc), make);
        let clutch = stand.line.add(c);
        let damper = HubDamper::new(&mut stand.line, (disc, input), hub());
        let hub = stand.line.add(damper);
        let housing = Kelvin::from_celsius(HOUSING)?;
        let dry = DryClutch::new(spec, clutch, housing);
        let cone = SynchroSpec {
            gears: GEARS.to_vec(),
            mu: 0.1,
            radius: Meters::new(0.055),
            angle: Radians::new(6.5 * PI / 180.0),
            index: RadiansPerSecond::new(2.0),
        };
        let made = SynchroBox::new(&mut stand.line, input, output, cone).with_strength(strength());
        let gears = stand.line.add(made);
        let shoe = ClutchSpec {
            faces: 2.0,
            outer: Meters::new(0.2),
            inner: Meters::new(0.15),
            friction: Stribeck::flat(0.4),
            runaway: KilogramMetersSquared::new(0.0),
        };
        let b = Clutch::new(&mut stand.line, wheels, None, shoe);
        let brakes = stand.line.add(b);
        let descent = Descent::new();
        let retarder = stand.line.add(Retarder::new(output, descent.law()));
        let oils = Oils::new(&mut stand, input, wheels, Kelvin::from_celsius(OILS)?)?;
        Some(Self {
            stand,
            engine,
            room,
            crank,
            disc,
            output,
            wheels,
            joint,
            whirl: Whirl::new(prop(true)),
            bearing: true,
            prop: Whirling::Straight,
            hub,
            clutch,
            dry,
            gears,
            brakes,
            retarder,
            descent,
            wiring: Wiring::new()?,
            release: ClutchRelease::new(),
            oils,
            crank_seal: CrankSeal::new(),
            driver: Driver::new(),
            hill: 0.0,
            braked: true,
            cranking: false,
            time: 0.0,
            torque: 0.0,
            carried: 0.0,
            mirror: Mirror::truck(),
        })
    }

    /// The step, s.
    #[must_use]
    pub const fn dt() -> f64 {
        DT
    }

    /// Fits a cover of twice the clamp, for pulling a heavy trailer, and the air servo that its pedal then needs; or the old one again. Says whether it is the heavy one.
    pub fn stiffen(&mut self) -> bool {
        let stiff = !self.release.helped();
        let spec = if stiff { heavy(clutch()) } else { clutch() };
        self.dry = DryClutch::new(spec, self.clutch, self.dry.plate());
        self.release.fit(stiff);
        stiff
    }

    /// Bleeds the truck's air away or fills it again; says whether it has air.
    pub fn bleed(&mut self) -> bool {
        self.release.bleed()
    }

    /// Asks the driver for gear `gear` (an index into [`GEARS`]), or neutral, through the clutch and the ring.
    pub fn change(&mut self, gear: Option<usize>) {
        self.driver.change(gear, false);
    }

    /// The gear the driver was last asked for, or neutral.
    #[must_use]
    pub const fn asked(&self) -> Option<usize> {
        self.driver.asked
    }

    /// Has the driver ram `gear`'s sleeve home past its ring.
    pub fn ram(&mut self, gear: usize) {
        self.driver.change(Some(gear), true);
    }

    /// Has the driver hold the clutch half up, or stop.
    pub fn ride(&mut self) {
        self.driver.ride();
    }

    /// The accelerator, 0 to 1.
    pub fn accelerate(&mut self, to: f64) {
        self.driver.foot = to.clamp(0.0, 1.0);
    }

    /// The accelerator, 0 to 1.
    #[must_use]
    pub const fn accelerator(&self) -> f64 {
        self.driver.foot
    }

    /// Puts the brakes on or lets them go.
    pub fn brake(&mut self, on: bool) {
        self.braked = on;
    }

    /// The hill it stands on, a fraction (0.12 is 12 %).
    pub fn slope(&mut self, hill: f64) {
        self.hill = hill.clamp(-0.3, 0.3);
    }

    /// Has the driver hold the truck to `kmh` down a hill, or leave the brakes alone.
    pub fn hold_to(&mut self, kmh: Option<f64>) {
        self.descent.held = kmh.map(|v| v / 3.6);
    }

    /// Switches the eddy-current retarder on, the oil one in its place, the engine's flap, its valves, or all off, in turn; and says
    /// which.
    pub const fn retard(&mut self) -> Option<Slower> {
        self.descent.retarder = match self.descent.retarder {
            None => Some(Slower::Eddies),
            Some(Slower::Eddies) => Some(Slower::Oil),
            Some(Slower::Oil) => Some(Slower::Flap),
            Some(Slower::Flap) => Some(Slower::Valves),
            Some(Slower::Valves) => None,
        };
        self.descent.retarder
    }

    /// Changes the brakes' pads and fluid, and lets them cool.
    pub fn service_brakes(&mut self) {
        self.descent.renew();
    }

    /// Leaves its batteries nearly flat, or charges them; and says whether they are flat.
    pub fn flatten(&mut self) -> bool {
        let flat = self.wiring.reading().left > 0.3;
        self.wiring.flatten(if flat { 0.1 } else { 0.95 });
        flat
    }

    /// Tears the crankshaft's rear seal, whose oil gets on the clutch each time it opens; or fits a new one, and washes the facings. Says whether it is torn now.
    pub fn oil(&mut self) -> bool {
        let torn = self.crank_seal.tear();
        if !torn {
            self.dry.facing_mut().oil = 0.0;
        }
        torn
    }

    /// Leaves its gearbox and its axle out in a night of frost, or finds them warm from the road again; and says whether they are frosty.
    /// The engine is kept warm (a block heater).
    pub fn freeze(&mut self) -> bool {
        let frosty = self.reading().oils.0[0] > 0.0;
        let (at, air) = if frosty { (FROST, FROST) } else { (OILS, 20.0) };
        if let (Some(at), Some(air)) = (Kelvin::from_celsius(at), Kelvin::from_celsius(air)) {
            self.oils.soak(&mut self.stand, at, air);
        }
        frosty
    }

    /// Whether its gearbox's output seal is sound.
    #[must_use]
    pub fn sealed(&self) -> bool {
        self.oils.sealed()
    }

    /// Tears the lip of its gearbox's output seal, or fits a new one; and says whether it is torn.
    pub fn tear_seal(&mut self) -> bool {
        self.oils.tear()
    }

    /// Lets the gearbox's oil out, but for a tenth, or fills it again (a seized box is a new one); and says whether it is out.
    pub fn drain(&mut self) -> bool {
        let out = self.reading().oils.2 > 0.5;
        self.oils.fill(&mut self.stand, if out { 0.1 } else { 1.0 });
        out
    }

    /// Wears the clutch as `launches` of 40 kJ would, cool, and the alternator's brushes by the road between them.
    pub fn wear(&mut self, launches: f64) {
        let cool = Kelvin::from_celsius(HOUSING).unwrap_or(Kelvin::STANDARD_AMBIENT);
        self.dry.facing_mut().slip(Joules::new(launches * 40e3), cool);
        self.wiring.wear(launches * BETWEEN);
    }

    /// Works the gear that is in for `hours` more of the pull it has now, for its teeth and their faces.
    pub fn haul(&mut self, hours: f64) {
        let rate = RadiansPerSecond::new(self.stand.motion(self.disc).1);
        let pull = NewtonMeters::new(self.carried);
        if let Some(b) = self.stand.line.get_mut(self.gears) {
            b.work(pull, rate, Seconds::new(3_600.0 * hours));
        }
    }

    /// Tears the prop shaft's centre bearing out of its bracket, or puts it back; and says whether it holds.
    pub fn unhang(&mut self) -> bool {
        self.bearing = !self.bearing;
        self.whirl.hold(prop(self.bearing));
        self.bearing
    }

    /// Fits a new disc, new gears and a new prop shaft on its bearing.
    pub fn mend(&mut self) {
        self.dry.renew();
        (self.bearing, self.prop, self.whirl) = (true, Whirling::Straight, Whirl::new(prop(true)));
        if let Some(j) = self.stand.line.get_mut(self.joint) {
            j.refit();
        }
        if let Some(b) = self.stand.line.get_mut(self.gears) {
            b.renew();
        }
    }

    /// Turns the starter, if the engine has stalled.
    pub fn start(&mut self) {
        self.cranking = self.stand.motion(self.crank).1 < STARTER.2;
    }

    /// The clutch's cover, facings and iron.
    #[must_use]
    pub const fn dry(&self) -> &DryClutch {
        &self.dry
    }

    /// The box.
    #[must_use]
    pub fn gearbox(&self) -> Option<&SynchroBox> {
        self.stand.line.get(self.gears)
    }

    /// The torque the road puts on the box's output driving it backward, N·m: the hill's pull and the air's drag.
    fn road(&self, turning: f64) -> f64 {
        let (mass, wheel, axle) = TRUCK;
        let speed = turning * wheel / axle;
        let force = mass * 9.81 * self.hill + 0.5 * 1.2 * DRAG.0 * speed * speed.abs();
        force * wheel / axle
    }

    /// The step's brakes: the pads' torque as far as they are on, the retarder's, and the rolling resistance always. Gives the
    /// share of what holds the wheels that is the pads'.
    fn hold(&mut self) -> f64 {
        let (mass, wheel, axle) = TRUCK;
        let rolling = DRAG.1 * mass * 9.81 * wheel / axle;
        let speed = self.stand.motion(self.wheels).1 * wheel / axle;
        let (pedal, excited) =
            self.descent.drive(speed, self.braked, (BRAKES, self.room.cooling.coolant(&self.room.net)), DT);
        // The hand brake's springs work on the pads with no fluid between.
        let grip = if self.braked && speed.abs() < 0.1 { 1.0 } else { self.descent.grip() };
        let pads = pedal * grip * BRAKES;
        if let Some(b) = self.stand.line.get_mut(self.brakes) {
            let clamp = b.clamp_for(NewtonMeters::new(rolling + pads));
            b.set_clamp(clamp);
        }
        let turning = (self.stand.motion(self.crank).1, self.stand.motion(self.output).1);
        let coils = self.descent.retarder == Some(Slower::Eddies);
        let field = self.wiring.step(turning, if coils { excited } else { 0.0 }, DT);
        let excited = if coils { field } else { excited };
        let law = self.descent.law();
        if let Some(r) = self.stand.line.get_mut(self.retarder) {
            r.set_law(law);
            r.set(excited);
        }
        pads / (rolling + pads)
    }

    /// The heat the step's braking made, into the discs and the retarder's rotors.
    fn heat_brakes(&mut self, pads: f64) {
        let (_, wheel, axle) = TRUCK;
        let (turning, rotors) = (self.stand.motion(self.wheels).1, self.stand.motion(self.output).1);
        let held = self.stand.line.get(self.brakes).map_or(0.0, |b| b.torque().value().abs());
        let eddies = match self.descent.retarder {
            Some(Slower::Oil) => 0.0,
            _ => self.stand.line.get(self.retarder).map_or(0.0, |r| r.heat_rate().value()),
        };
        self.descent.settle((pads * held * turning.abs(), eddies), (turning * wheel / axle, rotors), DT);
    }

    /// The engine's step on what its circuits give it, and theirs, with the oil retarder's heat in its water.
    fn run_engine(&mut self, (theta, omega): (f64, f64)) -> Outputs {
        let mut i = Inputs::warm(theta, omega, DT, 1.0);
        self.room.feed(&mut i);
        let (_, wheel, axle) = TRUCK;
        let ahead = self.stand.motion(self.wheels).1 * wheel / axle;
        let on = self.descent.engine(ahead, omega);
        if let Some(s) = &mut self.engine.slowing {
            s.on = on;
        }
        let out = self.engine.step(&i);
        let oil = match self.descent.retarder {
            Some(Slower::Oil) => self.stand.line.get(self.retarder).map_or(0.0, |r| r.heat_rate().value()),
            _ => 0.0,
        };
        let heated = Outputs { q_coolant: out.q_coolant + oil, ..out };
        let around = Surroundings { wind: DVec3::NEG_X * ahead, ..Surroundings::still() };
        self.room.run(&mut self.engine, (&i, &heated), omega, &around, Seconds::new(DT));
        out
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let (theta, omega) = self.stand.motion(self.crank);
        if let Some(b) = self.stand.line.get_mut(self.gears) {
            self.driver.drive(self.dry.cover(), self.dry.facing().thinned(), b, DT);
        }
        if let Some(g) = self.engine.governor.as_mut() {
            let (low, high) = SPEEDS;
            g.setpoint = (low + (high - low) * self.driver.accelerator()) * PI / 30.0;
        }
        self.cranking &= omega < STARTER.2;
        let out = self.run_engine((theta, omega));
        let (stall, slope) = if self.cranking { (STARTER.0, STARTER.0 / STARTER.1) } else { (0.0, 0.0) };
        self.stand.line.apply(self.crank, out.torque + stall + self.wiring.drags(), out.damping + slope);
        let going = self.stand.motion(self.wheels).1;
        let road = self.road(going);
        self.stand.line.apply(self.wheels, -road, 0.0);
        let pads = self.hold();
        let (travel, floor) = (self.driver.travel(), self.driver.floor());
        let at = self.release.press(travel, floor, self.dry.cover(), self.dry.facing().thinned(), DT);
        self.driver.stopped(at);
        self.dry.press(&mut self.stand.line, Meters::new(at));
        let prop = self.stand.line.get(self.joint).map_or(0.0, |j| j.torque().value());
        self.oils.settle(&mut self.stand, self.gears, prop);
        self.stand.step();
        let (next, metres) = (self.stand.motion(self.wheels).1, TRUCK.1 / TRUCK.2);
        let gains = MetersPerSecondSquared::new((next - going) * metres / DT);
        self.mirror.step(MetersPerSecond::new(next * metres), gains, Seconds::new(DT));
        let turns = self.stand.motion(self.wheels).1;
        self.oils.leak(&mut self.stand, turns, DT);
        self.oils.warm(&self.stand, self.stand.motion(self.wheels).1 * TRUCK.1 / TRUCK.2, DT);
        self.heat_brakes(pads);
        let housing = Kelvin::from_celsius(HOUSING).unwrap_or(Kelvin::STANDARD_AMBIENT);
        let speed = RadiansPerSecond::new(self.stand.motion(self.crank).1);
        self.dry.settle(&self.stand.line, speed, housing, Seconds::new(DT));
        let open = self.dry.clamp().value() <= 0.0;
        self.crank_seal.step(self.dry.facing_mut(), speed, open, Seconds::new(DT));
        self.prop = self.whirl.step(RadiansPerSecond::new(self.stand.motion(self.output).1), Seconds::new(DT));
        if let Some(j) = self.stand.line.get_mut(self.joint) {
            if self.prop == Whirling::Gone {
                j.cut();
            } else if j.sheared() {
                self.prop = Whirling::Gone;
            }
        }
        self.time += DT;
        self.torque += (out.torque - out.damping * omega - self.torque) * DT / SMOOTH;
        let carried = self.stand.line.get(self.clutch).map_or(0.0, |c| -c.torque().value());
        self.carried += (carried - self.carried) * DT / SMOOTH;
    }

    /// What it shows now.
    #[must_use]
    pub fn reading(&self) -> TruckReading {
        let rate = |s: Shaft| self.stand.motion(s).1;
        let (_, wheel, axle) = TRUCK;
        let b = self.gearbox();
        let gear = b.map_or(Synchro::Neutral, SynchroBox::state);
        let broken = match gear {
            Synchro::Engaged(g) => b.is_some_and(|b| b.broken(g)),
            _ => false,
        };
        let pitted = match gear {
            Synchro::Engaged(g) => b.map_or(0.0, |b| b.pitted(g)),
            _ => 0.0,
        };
        let rpm = 30.0 / PI;
        TruckReading {
            time: self.time,
            engine_rpm: rate(self.crank) * rpm,
            engine_torque: self.torque,
            road: rate(self.wheels) * wheel / axle * 3.6,
            output_rpm: rate(self.output) * rpm,
            pedal: self.driver.pedal(),
            leg: (self.release.feels().0, self.release.feels().1, self.release.helped()),
            slip: (rate(self.crank) - rate(self.disc)) * rpm,
            torque: self.carried,
            clamp: self.dry.clamp().value(),
            holds: self.dry.holds(&self.stand.line).value(),
            face: self.dry.face().value() - 273.15,
            worn: self.dry.facing().worn().value(),
            state: self.dry.state(),
            gear,
            broken,
            pitted,
            clash: b.map_or(0.0, |b| b.clash().value()),
            riding: self.driver.riding(),
            hub: self.stand.line.get(self.hub).map_or(0.0, |h| h.twist().value()),
            hill: self.hill,
            braked: self.braked,
            stalled: rate(self.crank) < 0.3 * SPEEDS.0 / rpm,
            bearing: self.bearing,
            bow: self.whirl.bow().value(),
            prop: self.prop,
            held: self.descent.held.map(|v| 3.6 * v),
            foot: self.descent.foot(),
            brakes: self.descent.celsius(),
            boiled: self.descent.boiled(),
            retarded: self.stand.line.get(self.retarder).map_or(0.0, |r| r.torque().value().abs()),
            slower: self.descent.retarder,
            exhaust: self.engine.air.p_exhaust,
            water: self.room.cooling.coolant(&self.room.net) - 273.15,
            crank_seal: (self.crank_seal.torn(), 1e3 * self.crank_seal.lost().value(), self.dry.facing().oil),
            oils: self.oils.reading(&self.stand),
            seeps: self.oils.seeps(),
            wiring: self.wiring.reading(),
            inside: self.oils.inside(&self.stand),
            mirror: (1e3 * self.mirror.blur().value(), 0.5 * self.mirror.image()[0].value(), self.mirror.tight < 1.0),
        }
    }

    /// Loosens its mirror's clamps, or does them up; says whether they are loose.
    pub const fn loosen_mirror(&mut self) -> bool {
        let loose = self.mirror.tight >= 1.0;
        self.mirror.tight = if loose { 0.5 } else { 1.0 };
        loose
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
