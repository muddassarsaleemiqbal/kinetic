//! Bench 4's backhoe loader (`PLAN.md` §23.1's hydraulics on one machine; `docs/catalogue/hydraulics.md`): a 4.5 L diesel on one gear pump,
//! whose oil goes to the steering first and then through a pilot-operated bank to the loader, a stabiliser and a breaker.
//!
//! - **The steering is first.** A load-sensing priority valve gives the steering unit what it meters and the bank the rest: turned
//!   hard while the loader lifts, the lift slows and the wheels do not.
//! - **Joysticks** set pressure-reducing valves, whose pilot oil moves the bank's spools against their springs. The lift pushed past lower
//!   **floats**; the bucket pushed past dump **regenerates**, twice as fast.
//! - **Load holding.** The stabiliser's leg stands on a pilot-operated check with its lever let go. The lift has a **burst valve** in
//!   its port: with its hose burst the load stops where it was, and the pump, if the lever is left up, empties the tank on the ground.
//! - **Air in the oil.** With the tank low its suction draws air. The oil goes milky, the pump gives less, and the rams spring.
//! - **The breaker** takes 50 to 80 L/min, less than the pump gives at full speed, so it is run with the engine let down; its point goes
//!   into a slab of concrete and breaks its edge off piece by piece (`kn_impact::Breaking`).
//! - **Its hose is on a quick coupling.** Pulled apart under pressure, the machine's half keeps it behind its shut spool, and no arm pushes
//!   the halves together again until the lever has let it down.

use core::f64::consts::PI;

use kn_math::DVec3;

use kn_couple_machines::{
    Cooling, CoolingInputs, CoolingSpec, FuelInputs, FuelSpec, FuelSystem, LubeSpec, Lubrication, Neck, Nozzle,
    NozzleSpec, Outside, TankAir, Weigher, WeigherSpec,
};
use kn_engine::engine::{Engine, Inputs};
use kn_engine::friction::{OilGrade, OilPump};
use kn_engine::governor::Governor;
use kn_impact::{Breaking, Point};
use kn_net::dc::{Alternator, Battery, DcMachine, DiodeFault, Saturation, Switch};
use kn_net::fluid::{AirInOil, BreakerSpec, DIESEL, Fluid, Joystick};
use kn_net::{Domain, Handle, Network, Node, PortDrive, PortMotion};
use kn_storage::tank::{Tank, TankSpec};
use kn_units::{
    Amps, Coulombs, CubicMeters, CubicMetersPerRadian, CubicMetersPerSecond, Henries, JoulesPerKilogram,
    JoulesPerKilogramKelvin, Kelvin, KilogramsPerCubicMeter, KilogramsPerSecond, Meters, MetersPerSecond, Newtons,
    Ohms, PascalSeconds, Pascals, Radians, RadiansPerSecond, Seconds, SquareMeters, VoltSecondsPerRadian, Watts,
};

use super::specs::four_five;

mod oil;
pub use oil::Function;
use oil::{Circuit, lay, turning};

const DT: f64 = 1.0 / 240.0;
const RPM: f64 = PI / 30.0;
/// The hand throttle's steps, r/min, and the crank's inertia with its flywheel, kg·m² (estimate).
pub const SPEEDS: [f64; 4] = [900.0, 1_200.0, 1_700.0, 2_200.0];
const INERTIA: f64 = 1.8;
/// The tank's oil, L, its floor, m², and its suction pipe's bore and how high it stands off the floor, m.
const TANK: (f64, f64) = (60.0, 0.15);
const MOUTH: (f64, f64) = (0.050, 0.03);
/// What rests on the lift's rod, N: its arms and bucket; on the leg's, a corner of the machine. Where the ground takes them, m.
const WEIGHTS: (f64, f64) = (48e3, 30e3);
const GROUND: (f64, f64) = (0.04, 0.30);
/// The ground under either: its stiffness, N/m, and damping, N·s/m.
const EARTH: (f64, f64) = (3e6, 6e4);
/// What the lift's pins and seals and its arms' spring take from it, N·s/m: a tenth of its load at its working speed (estimate).
const PINS: f64 = 3e4;
/// The tyres' scrub on the steering's rod, N, and the speed it comes in over, m/s.
const SCRUB: (f64, f64) = (18e3, 0.01);
/// The bucket's weight on its rod as it hangs, N.
const HANGS: f64 = 4e3;
/// The hole a burst leaves in the lift's hose, m².
const HOLE: f64 = 150e-6;
/// The slab: its strength, Pa, thickness and how far in the point is set, m; and what setting the breaker anew takes, s.
const SLAB: (f64, f64, f64) = (30e6, 0.20, 0.25);
const RESET: f64 = 4.0;
/// What a person pushes a coupling together with, both hands, N (estimate).
const ARMS: f64 = 400.0;
/// Gravity, m/s².
const G: f64 = 9.806_65;
/// Its fuel: the tank, L, and what the engine burns at its rated speed, kg/s (4.5 L, about 55 kW at 2,200 r/min and
/// 240 g/kWh, so 3.67 g/s).
const FUEL: f64 = 130.0;
/// The tank's inside, m (along, up, across: 135 L), and how far its pick-up stands off the floor, m.
const TANK_SIZE: (f64, f64, f64) = (0.90, 0.50, 0.30);
const PICKUP: f64 = 0.005;
/// Its filler neck: the widest spout its mouth takes, m, the neck's bore, m², and how long the neck is, m.
const NECK: (f64, f64, f64) = (0.032, 0.05, 0.25);
/// How damp the air round it is, 0 to 1 (an ordinary day).
const DAMP: f64 = 0.6;
/// Its electrics: the starter's ring gear, the alternator's pulley to one turn of the crank, and the battery: six
/// cells of 90 Ah with 6 mΩ in them (a 760 A cranking battery, as bench 1's).
const RING: f64 = 10.5;
const PULLEY: f64 = 2.4;
const BATTERY: (f64, f64) = (90.0, 0.006);
/// The crank speed the starter's one-way clutch lets go at, rad/s (about 450 r/min).
const FIRES: f64 = 47.0;
const BURNS: f64 = 3.67e-3;
/// The fuel's temperature on an ordinary day and on a cold morning, °C.
const DAYS: (f64, f64) = (20.0, -12.0);
/// What lies under the pick-up and cannot be drawn, m³: the last 50 mL of the tank.
const DREGS: f64 = 5e-5;
/// The water it starts at, °C: a machine already at work, as its engine's own warm start says.
const WARM: f64 = 85.0;
/// The air round it, Pa.
const ATMOSPHERE: f64 = 101_325.0;
/// Warm oil, K: the temperature its engine's friction takes as its reference.
const WARM_OIL: f64 = 363.15;
/// Its lubrication: the pump's displacement per crank radian, cc/rev; the clean filter's drop, Pa, at the speed its
/// engine's own pump law is given at; the gallery's oil, m³; and the sump's floor, m², its capacity and what is in
/// it, m³ (a 4.5 L diesel's, in the shape of `kn_couple_machines::lube`'s own example).
const LUBE: (f64, f64, f64) = (18.0, 0.3e5, 0.6e-3);
const SUMP: (f64, f64, f64) = (0.12, 16e-3, 14e-3);
/// What its engine gives its water at full load, W: a 4.5 L diesel of about 55 kW gives its coolant about as much
/// again (Heywood, section 12.2: a third of the fuel's energy each to the shaft, the exhaust and the coolant).
const HEAT: f64 = 50e3;
/// Its weigher: the rod speeds it weighs between, m/s, and the travel it weighs over, m (this machine's set-up).
const WEIGHS: (f64, f64) = (0.140, 0.185);
const OVER: (f64, f64) = (0.25, 0.55);

/// What the bench shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BackhoeReading {
    /// Time, s.
    pub time: f64,
    /// The engine's speed, r/min, and its torque over its pulses, N·m.
    pub engine: (f64, f64),
    /// The pump's flow, L/min, and its line's pressure and the bank's, bar.
    pub pump: (f64, f64, f64),
    /// The steering's and the bank's shares of it, L/min.
    pub shares: [f64; 2],
    /// Each function's spool, −2 to 2.
    pub spools: [f64; 4],
    /// The travel, m, and speed, m/s, of the steering's rod, the lift's, the bucket's and the leg's.
    pub rams: [(f64, f64); 4],
    /// The pressure under the lift and the leg, bar.
    pub holds: [f64; 2],
    /// How far open the lift's burst valve and the leg's check stand, 0 to 1.
    pub valves: [f64; 2],
    /// The oil left in the tank, L, and the share of air in it.
    pub tank: (f64, f64),
    /// The breaker's line, bar, its blows a second and the energy of each, J.
    pub breaker: (f64, f64, f64),
    /// Whether its hose is coupled on, and the push it takes to couple it as its two halves stand, N.
    pub coupling: (bool, f64),
    /// How deep its point is, m, and the concrete broken off, L.
    pub slab: (f64, f64),
    /// What is in the loader's bucket, kg, and what the weigher last made of it.
    pub bucket: (f64, Option<f64>),
    /// The diesel left in the tank, L, the share of it reaching the engine, and the rail's pressure, bar.
    pub fuel: (f64, f64, f64),
    /// What is wrong with the fuel: the share of the filter clogged, whether its lift pump works, and whether it stands
    /// out on a cold morning with summer diesel in it.
    pub fuel_faults: (f64, bool, bool),
    /// Its cooling: the block's metal and the water leaving it, °C, and the fan's speed, r/min.
    pub water: (f64, f64, f64),
    /// Its lubrication: the gallery's pressure, bar, the oil in the sump, L, and the share of its filter clogged.
    pub oil: (f64, f64, f64),
    /// Its fuel tank's air: how far over the air outside it stands, mbar, the water under the fuel, mL, and whether
    /// dirt has blocked the cap's valves.
    pub fuel_tank: (f64, f64, bool),
    /// Its electrics: the bus, V, what the starter draws, A, the battery's charge, 0 to 1, and the swing in the
    /// alternator's current, A.
    pub electric: (f64, f64, f64, f64),
    /// What is wrong with the cooling: its belt, where its thermostat is stuck if it is, and the share of its core
    /// covered.
    pub water_faults: (bool, Option<f64>, f64),
    /// Filling it: what the nozzle pours, L/min, whether it has clicked off, and what it has spilled, L.
    pub fill: (f64, bool, f64),
    /// Whether every step's network has settled.
    pub settled: bool,
}

/// How the machine's payload weigher is set up: the lift's own sizes, what the empty arms and bucket take from its rod,
/// and what its pins and seals take at the speed it weighs at. One kilogram in the bucket is one kilogram on the rod on
/// this bench, where the arms work along the rod's line.
fn weigher() -> WeigherSpec {
    WeigherSpec {
        bore: Meters::new(0.115),
        rod: Meters::new(0.060),
        rams: 1.0,
        empty: Newtons::new(WEIGHTS.0),
        friction: Newtons::new(PINS * 0.161),
        rub: 0.0,
        band: (MetersPerSecond::new(WEIGHS.0), MetersPerSecond::new(WEIGHS.1)),
        over: (Meters::new(OVER.0), Meters::new(OVER.1)),
        lever: G,
    }
}

/// Its fuel system: a common-rail diesel's, its lift pump on the crank, filled with summer diesel.
fn fuelled(net: &mut Network<f64>) -> FuelSystem {
    let rated = RadiansPerSecond::new(SPEEDS[3] * RPM);
    let spec = FuelSpec::diesel(KilogramsPerSecond::new(BURNS), rated, DIESEL, false, false);
    FuelSystem::lay(net, &spec, DIESEL)
}

/// The bus's volts.
fn net_volts(wires: &Electrics) -> f64 {
    wires.net.get(wires.battery).map_or(0.0, |b| b.terminal_voltage().value())
}

/// What the starter draws, A.
fn starter_amps(wires: &Electrics) -> f64 {
    wires.net.get(wires.starter).map_or(0.0, |m| m.current().value().abs())
}

/// How much charge is left in the battery, 0 to 1.
fn battery_charge(wires: &Electrics) -> f64 {
    wires.net.get(wires.battery).map_or(0.0, Battery::state_of_charge)
}

/// Its electrics laid in their own circuit: the battery, the key, the starter and the alternator.
struct Electrics {
    net: Network<f64>,
    live: Node,
    battery: Handle<Battery>,
    key: Handle<Switch>,
    starter: Handle<DcMachine>,
    alternator: Handle<Alternator>,
}

/// Its electrics: a 12 V battery, a key to a series starter through its ring gear, and an alternator on the fan
/// belt's pulley holding the bus at 14.4 V (`kn_net::dc`'s own regulator).
fn electrics() -> Electrics {
    let mut net = Network::<f64>::default();
    let live = net.node(Domain::Electric);
    let turned = net.node(Domain::Electric);
    let amp_hours = Coulombs::from_amp_hours(BATTERY.0);
    let battery = net.add(Battery::lead_acid(live, Node::REFERENCE, 6, Ohms::new(BATTERY.1), amp_hours));
    let key = net.add(Switch::new(live, turned));
    let starter = net.add(super::specs::starter(turned));
    let field = Saturation { saturated: 1.0, knee: Amps::new(3.0), residual: 0.02 };
    let alternator = Alternator::new(
        (live, Node::REFERENCE),
        VoltSecondsPerRadian::new(0.164),
        (Ohms::new(0.05), Henries::new(2.8e-4), 6),
        (Ohms::new(3.0), Henries::new(0.3), field),
    );
    let alternator = net.add(alternator);
    Electrics { net, live, battery, key, starter, alternator }
}

/// Its fuel tank: a baffled box of 135 L with its pick-up 5 mm off the floor, and the air over the fuel, which
/// breathes through the cap and leaves its water under the fuel.
fn tank() -> (Tank, TankAir) {
    let spec = TankSpec {
        shape: kn_storage::tank::Shape::Box,
        size: DVec3::new(TANK_SIZE.0, TANK_SIZE.1, TANK_SIZE.2),
        density: DIESEL.density.value(),
        baffles: 1,
        walls: 0,
        pickup: DVec3::new(0.0, PICKUP - 0.5 * TANK_SIZE.1, 0.0),
    };
    let tank = Tank::new(spec, CubicMeters::new(1e-3 * FUEL));
    let air = TankAir::new(&tank, &outside(Kelvin::STANDARD_AMBIENT));
    (tank, air)
}

/// Its filler neck: a 50 mm neck a quarter of a metre long, its mouth made for a diesel spout.
fn neck() -> Neck {
    Neck {
        mouth: Meters::new(NECK.0),
        bore: SquareMeters::new(0.25 * core::f64::consts::PI * NECK.1 * NECK.1),
        rise: Meters::new(NECK.2),
    }
}

/// The air round the machine at `day`.
fn outside(day: Kelvin) -> Outside {
    Outside { pressure: Pascals::new(ATMOSPHERE), temperature: day, humidity: DAMP }
}

/// Its cooling: a pump and a fan on the crank, a wax thermostat, a radiator and a closed header.
fn cooled(net: &mut Network<f64>) -> Option<Cooling> {
    let rated = RadiansPerSecond::new(SPEEDS[3] * RPM);
    let spec = CoolingSpec::diesel(Watts::new(HEAT), rated)?;
    Some(Cooling::lay(net, &spec, Kelvin::from_celsius(WARM)?))
}

/// Its lubrication: a gear pump on the crank through a filter to the gallery, the bearings leaking back to the sump,
/// laid to its engine's own pump law (`four_five`: 4 bar at 2,200 r/min, relieving at 5 bar) and its 15W-40.
fn lubricated(net: &mut Network<f64>) -> Lubrication {
    let rated = SPEEDS[3] * RPM;
    let pump = OilPump::sized(4.0e5, rated, 5.0e5);
    let grade = OilGrade::sae_15w40();
    let oil = Fluid {
        density: KilogramsPerCubicMeter::new(845.0),
        viscosity: PascalSeconds::new(grade.dynamic(WARM_OIL)),
        bulk_modulus: Pascals::new(1.5e9),
        specific_heat: JoulesPerKilogramKelvin::new(1_900.0),
        heating_value: JoulesPerKilogram::new(0.0),
    };
    let spec = LubeSpec {
        displacement: CubicMetersPerRadian::from_cc_per_rev(LUBE.0),
        filter_drop: Pascals::new(LUBE.1),
        rated_speed: rated,
        gallery: CubicMeters::new(LUBE.2),
        sump: (SquareMeters::new(SUMP.0), CubicMeters::new(SUMP.1), CubicMeters::new(SUMP.2)),
    };
    Lubrication::lay(net, &pump, &spec, oil)
}

/// The backhoe loader.
pub struct Backhoe {
    engine: Engine,
    oil: Circuit,
    air: AirInOil,
    /// The oil out of the tank and on the ground, m³.
    lost: f64,
    burst: bool,
    levers: [f64; 4],
    wheel: f64,
    speed: usize,
    shaft: (f64, f64),
    slab: Breaking,
    /// How long until the breaker stands on its next place, s.
    moves: f64,
    broken: f64,
    torque: f64,
    /// What is in the loader's bucket, kg, and the weigher watching its arms.
    load: f64,
    weigher: Weigher,
    /// Its fuel system in its own circuit, the diesel left in the tank, m³, and what the engine last asked for, kg/s.
    fuel: Network<f64>,
    supply: FuelSystem,
    diesel: Tank,
    breather: TankAir,
    asked: f64,
    /// Its cooling in its own circuit, and what the engine last gave its water, W, and in gas through a gasket, kg/s.
    water: Network<f64>,
    cooling: Cooling,
    heat: (f64, f64),
    /// Its electrics: battery, key, starter and alternator in their own circuit, whether the key is turned, and how
    /// far the starter and the alternator have turned, rad.
    wires: Electrics,
    cranking: bool,
    turned: (f64, f64),
    /// How far its fan has turned, rad, which its viscous clutch keeps behind its belt.
    fanned: f64,
    /// The nozzle in its filler neck, the neck, and what the nozzle last poured, m³/s.
    filling: (Nozzle, Neck, f64),
    /// How hard a hand works the fuel primer, 0 to 1.
    primer: f64,
    /// Its lubrication in its own circuit, its oil's grade, and what is wrong with it: the share of the oil filter
    /// clogged and the hole at the gallery, m².
    sump: Network<f64>,
    lube: Lubrication,
    grade: OilGrade,
    oiling: (f64, f64),
    /// The fuel's temperature.
    cold: Kelvin,
    reading: BackhoeReading,
}

impl Backhoe {
    /// Its engine, to read.
    #[must_use]
    pub const fn engine(&self) -> &Engine {
        &self.engine
    }

    /// The machine idling at 1,700 r/min with its bucket on the ground. `None` if its engine cannot be built.
    #[must_use]
    pub fn new() -> Option<Self> {
        let speed = 2;
        let rate = SPEEDS.get(speed).copied()? * RPM;
        let governor = Governor::placed(rate, 0.04, INERTIA, 500.0, 6.0);
        let engine = Engine::new(four_five(Some(governor))?, 0.3, 101_325.0, 293.15, 353.15).ok()?;
        let mut fuel_net = Network::<f64>::default();
        let supply = fuelled(&mut fuel_net);
        let (diesel, breather) = tank();
        let mut water_net = Network::<f64>::default();
        let cooling = cooled(&mut water_net)?;
        let mut sump_net = Network::<f64>::default();
        let lube = lubricated(&mut sump_net);
        let point = Point::moil(BreakerSpec::LIGHT.tool);
        let slab = Breaking::new(point, Pascals::new(SLAB.0), Meters::new(SLAB.1), Meters::new(SLAB.2));
        Some(Self {
            engine,
            oil: lay(),
            air: AirInOil::default(),
            lost: 0.0,
            burst: false,
            levers: [0.0; 4],
            wheel: 0.0,
            speed,
            shaft: (0.3, rate),
            slab,
            moves: 0.0,
            broken: 0.0,
            torque: 0.0,
            load: 0.0,
            weigher: Weigher::new(weigher()),
            fuel: fuel_net,
            supply,
            diesel,
            breather,
            asked: 0.0,
            water: water_net,
            cooling,
            heat: (0.0, 0.0),
            wires: electrics(),
            cranking: false,
            turned: (0.0, 0.0),
            fanned: 0.0,
            filling: (Nozzle::new(NozzleSpec::diesel()), neck(), 0.0),
            primer: 0.0,
            sump: sump_net,
            lube,
            grade: OilGrade::sae_15w40(),
            oiling: (0.0, 0.0),
            cold: Kelvin::from_celsius(DAYS.0)?,
            reading: BackhoeReading { settled: true, ..BackhoeReading::default() },
        })
    }

    /// The step, s.
    #[must_use]
    pub const fn dt() -> f64 {
        DT
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> BackhoeReading {
        self.reading
    }

    /// Tips `function`'s lever to `to`, −1 to 1: out, up or on first. Past either end its detent holds it: −2 floats the lift, 2 regenerates
    /// the bucket.
    pub fn tip(&mut self, function: Function, to: f64) {
        for (lever, _) in self.levers.iter_mut().zip(Function::ALL).filter(|(_, f)| *f == function) {
            *lever = to.clamp(-2.0, 2.0);
        }
    }

    /// Where `function`'s lever stands.
    #[must_use]
    pub fn lever(&self, function: Function) -> f64 {
        self.levers.iter().zip(Function::ALL).find(|(_, f)| *f == function).map_or(0.0, |(l, _)| *l)
    }

    /// Turns the steering wheel at `rate`, −1 to 1 of a hard turn.
    pub fn steer(&mut self, rate: f64) {
        self.wheel = rate.clamp(-1.0, 1.0);
    }

    /// Which way the steering wheel is being turned.
    #[must_use]
    pub const fn wheel(&self) -> f64 {
        self.wheel
    }

    /// The hand throttle a step up or down.
    pub fn throttle(&mut self, up: bool) {
        self.speed = if up { (self.speed + 1).min(SPEEDS.len() - 1) } else { self.speed.saturating_sub(1) };
        let rate = SPEEDS.get(self.speed).copied().unwrap_or(900.0) * RPM;
        if let Some(g) = self.engine.governor.as_mut() {
            g.setpoint = rate * (1.0 + g.droop * g.output);
        }
    }

    /// Bursts the lift's hose, or puts a new one on and fills the tank; says whether it is burst.
    pub fn burst(&mut self) -> bool {
        self.burst = !self.burst;
        if !self.burst {
            self.lost = 0.0;
        }
        let hole = if self.burst { HOLE } else { 0.0 };
        if let Some(h) = self.oil.net.get_mut(self.oil.burst) {
            h.set_area(SquareMeters::new(hole));
        }
        self.burst
    }

    /// Pulls the breaker's coupling apart, or pushes it together as hard as a person can; says whether it is together.
    pub fn couple(&mut self) -> bool {
        let Some(c) = self.oil.net.get_mut(self.oil.coupling) else { return false };
        if c.joined() {
            self.lost += c.part().value();
            return false;
        }
        c.join(Newtons::new(ARMS))
    }

    /// Fills the fuel tank to `litres`, or drains it to nothing with 0: with its cap off, so the air over the fuel is the air outside.
    pub fn refuel(&mut self, litres: f64) {
        self.diesel.set_liquid(CubicMeters::new(1e-3 * litres.clamp(0.0, FUEL)));
        self.breather.open(&self.diesel, &outside(self.cold));
    }

    /// Works the hand primer at `hard`, 0 to 1, which drives the air out through the bleed after the tank has run dry.
    pub fn prime(&mut self, hard: f64) {
        self.primer = hard.clamp(0.0, 1.0);
    }

    /// Turns the key to the starter, or lets it go. The starter's one-way clutch lets go once the engine fires.
    pub fn crank(&mut self, on: bool) {
        self.cranking = on;
    }

    /// Leaves the battery at `share` of its charge, 0 flat and 1 full.
    pub fn battery(&mut self, share: f64) {
        let fresh = Battery::lead_acid(
            self.wires.live,
            Node::REFERENCE,
            6,
            Ohms::new(BATTERY.1),
            Coulombs::from_amp_hours(BATTERY.0),
        )
        .charged_to(share.clamp(0.0, 1.0));
        if let Some(b) = self.wires.net.get_mut(self.wires.battery) {
            *b = fresh;
        }
    }

    /// Opens one of the alternator's diodes, or mends it.
    pub fn diode(&mut self, open: bool) {
        if let Some(a) = self.wires.net.get_mut(self.wires.alternator) {
            a.set_diode_fault(open.then_some(DiodeFault::Open));
        }
    }

    /// Blocks the cap's valves with dirt, so the tank cannot breathe, or clears them.
    pub fn cap(&mut self, blocked: bool) {
        self.breather.blocked = blocked;
        if !blocked {
            self.breather.open(&self.diesel, &outside(self.cold));
        }
    }

    /// Puts `litres` of water in the tank, which lies under the fuel where the pick-up finds it.
    pub fn water(&mut self, litres: f64) {
        self.breather.wet(CubicMeters::new(1e-3 * litres.max(0.0)));
    }

    /// Drains `litres` of that water off the bottom of the tank.
    pub fn drain_water(&mut self, litres: f64) {
        self.breather.take(CubicMeters::new(1e-3 * litres.max(0.0)));
    }

    /// Clogs `share` of the fuel filter's media, 0 clean and 1 shut.
    pub fn clog(&mut self, share: f64) {
        self.supply.faults.clogged = share.clamp(0.0, 1.0);
    }

    /// Kills the lift pump, or mends it.
    pub fn lift_pump(&mut self, works: bool) {
        self.supply.faults.lift = works;
    }

    /// A cold morning, or an ordinary day: summer diesel waxes at −5 °C (EN 116), so on the cold morning its filter
    /// plugs. `None` if the day is no temperature.
    pub fn morning(&mut self, cold: bool) -> Option<()> {
        self.cold = Kelvin::from_celsius(if cold { DAYS.1 } else { DAYS.0 })?;
        Some(())
    }

    /// Clogs `share` of the oil filter's media, 0 clean and 1 shut, past which it goes on its bypass.
    pub fn oil_filter(&mut self, share: f64) {
        self.oiling.0 = share.clamp(0.0, 1.0);
        self.lube.clog(&mut self.sump, self.oiling.0);
    }

    /// Opens a hole of `area` m² at the gallery: a cut oil line.
    pub fn oil_line(&mut self, area: f64) {
        self.oiling.1 = area.max(0.0);
        self.lube.cut(&mut self.sump, SquareMeters::new(self.oiling.1));
    }

    /// Takes `litres` of oil out of the sump.
    pub fn drain_oil(&mut self, litres: f64) {
        self.lube.lose(&mut self.sump, CubicMeters::new(1e-3 * litres.max(0.0)));
    }

    /// Takes the belt that turns its pump and fan, or fits a new one.
    pub fn fan_belt(&mut self, works: bool) {
        self.cooling.faults.belt = works;
    }

    /// Sticks its thermostat where `at` says, 0 shut and 1 open, or frees it with `None`.
    pub fn thermostat(&mut self, at: Option<f64>) {
        self.cooling.faults.thermostat = at.map(|a| a.clamp(0.0, 1.0));
    }

    /// Covers `share` of the radiator's face with chaff, mud or a sheet of cardboard.
    pub fn cover(&mut self, share: f64) {
        self.cooling.faults.covered = share.clamp(0.0, 1.0);
    }

    /// Puts `kg` in the loader's bucket, and forgets what the weigher last made of it.
    pub fn fill(&mut self, kg: f64) {
        self.load = kg.max(0.0);
        self.weigher.clear();
    }

    /// What the weigher makes of the bucket's load from a weighing each way, kg, once the arms have been through its
    /// band rising and falling.
    #[must_use]
    pub fn weighed_both_ways(&self) -> Option<f64> {
        self.weigher.both().map(kn_units::Kilograms::value)
    }

    /// Lets `litres` out of the tank.
    pub fn drain(&mut self, litres: f64) {
        self.lost = (self.lost + 1e-3 * litres).clamp(0.0, 1e-3 * TANK.0);
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let dt = Seconds::new(DT);
        self.pilot();
        self.aerate(dt);
        let (theta, omega) = self.shaft;
        for p in self.oil.pumps {
            self.oil.net.set_motion(p, turning(omega.max(0.0)));
        }
        for r in &self.oil.rams {
            r.sense(&mut self.oil.net);
        }
        let settled = self.oil.net.solve(dt).is_ok_and(|r| r.converged);
        let (mut load, mut eases) = (0.0, 0.0);
        for p in self.oil.pumps {
            if let Some(PortDrive::Torque { torque, damping }) = self.oil.net.drive(p) {
                load += torque.value();
                eases += damping.value();
            }
        }
        let share = self.fuel_step(omega);
        let (block, drag) = self.water_step(omega);
        let gallery = self.oil_step((omega, theta), block);
        let electric = self.wires_step(omega, self.cooling.faults.belt);
        let mut inputs = Inputs::warm(theta, omega, DT, 0.0);
        inputs.fuel_supply = share;
        inputs.t_coolant = block;
        inputs.t_oil = block;
        inputs.oil_pressure = Some(gallery);
        load -= drag;
        load += electric;
        let out = self.engine.step(&inputs);
        self.asked = out.fuel_asked;
        self.heat = (out.q_coolant, out.gas_to_coolant);
        let next = (INERTIA * omega + DT * (out.torque + load)) / (INERTIA + DT * (out.damping + eases));
        self.shaft = (theta + next.max(0.0) * DT, next.max(0.0));
        self.torque += (out.torque - out.damping * next - self.torque) * DT / 0.25;
        let pushes = self.pushes();
        for (r, push) in self.oil.rams.iter_mut().zip(pushes) {
            r.step(&mut self.oil.net, push, DT);
        }
        self.weigh(dt);
        self.oil.net.commit();
        self.strike();
        if self.burst {
            let out = self.oil.net.get(self.oil.burst).map_or(0.0, |h| h.flow().value());
            self.drain(1e3 * out.max(0.0) * DT);
        }
        self.reading.time += DT;
        self.reading.settled &= settled;
        self.read();
    }

    /// The levers' reducers, and the spools where the pilot oil has put them; a lever in its detent carries its spool on past its end.
    fn pilot(&mut self) {
        let mut levers = self.levers;
        let [.., breaker] = &mut levers;
        // The driver lets it go while the point is set anew.
        *breaker = if self.moves > 0.0 { 0.0 } else { *breaker };
        let net = &mut self.oil.net;
        for (section, lever) in self.oil.sections.iter().zip(levers) {
            for (r, p) in section.reducers.iter().zip(Joystick::MACHINE.asks(lever)) {
                if let Some(r) = net.get_mut(*r) {
                    r.set(p);
                }
            }
            let spool = net.get(section.caps).map_or(0.0, |c| c.spool());
            let held = lever.abs() > 1.0 && spool.abs() >= 0.95;
            if let Some(v) = net.get_mut(section.valve) {
                v.command = if held { lever } else { spool };
            }
        }
        if let Some(v) = net.get_mut(self.oil.steering) {
            v.command = self.wheel;
        }
    }

    /// The tank's level, the air its suction draws, and the bubbles through the circuit.
    fn aerate(&mut self, dt: Seconds) {
        let left = 1e-3 * TANK.0 - self.lost;
        let over = Meters::new((left / TANK.1 - MOUTH.1).max(0.0));
        let flow = CubicMetersPerSecond::new(self.reading.pump.0 / 6e4);
        let drawn = AirInOil::drawn(over, Meters::new(MOUTH.0), flow);
        self.air.step(CubicMeters::new(left.max(5e-3)), flow * drawn, dt);
        let share = self.air.share();
        let net = &mut self.oil.net;
        for p in self.oil.pumps {
            if let Some(p) = net.get_mut(p) {
                p.set_air(1.0 - (1.0 - drawn) * (1.0 - share));
            }
        }
        for &v in &self.oil.volumes {
            if let Some(v) = net.get_mut(v) {
                v.set_air(share);
            }
        }
        for r in &self.oil.rams {
            if let Some(c) = net.get_mut(r.cylinder) {
                c.set_air(share);
            }
        }
    }

    /// What works on each rod but its oil: a force out, N, and a drag, N·s/m.
    fn pushes(&self) -> [(f64, f64); 4] {
        let [steers, lift, bucket, leg] = self.oil.rams;
        let rests = |r: super::ram::Ram, weight: f64, ground: f64| {
            let in_it = ground - r.at;
            if in_it > 0.0 { (EARTH.0 * in_it - weight, EARTH.1) } else { (-weight, PINS) }
        };
        // The leg stands out to the ground and takes its corner from there on: the other way about.
        let stands = (leg.at - GROUND.1).max(0.0);
        let holds = (EARTH.0 * stands).min(WEIGHTS.1);
        [
            (0.0, SCRUB.0 / (steers.speed.abs() + SCRUB.1)),
            rests(lift, WEIGHTS.0 + G * self.load, GROUND.0),
            (HANGS * (0.5 - bucket.at / bucket.stroke), 3e3),
            (-holds, if stands > 0.0 { EARTH.1 } else { 2e3 }),
        ]
    }

    /// The breaker on its slab: pressed on it while its section is open and it stands somewhere.
    fn strike(&mut self) {
        self.moves = (self.moves - DT).max(0.0);
        let on = self.lever(Function::Breaker) > 0.0 && self.moves <= 0.0;
        let Some(h) = self.oil.net.get_mut(self.oil.hammer) else { return };
        h.press(on);
        let (blows, energy) = h.struck();
        for _ in 0..blows {
            let off = self.slab.blow(energy).off.value();
            if off > 0.0 {
                self.broken += 1e3 * off;
                self.moves = RESET;
            }
        }
    }

    /// Puts a diesel nozzle in the filler and holds its trigger, or takes it out again. Taking it out arms its
    /// latch, so a nozzle that has clicked off fills again on the next go.
    pub fn fuel_up(&mut self, on: bool) {
        if on {
            self.filling.0.squeeze(1.0);
        } else {
            self.filling.0.reset();
        }
    }

    /// Pours what the nozzle gives into the tank for a step, m³. Its neck's foot stands at the level a full tank
    /// holds, so what is left to fill is the drop the nozzle pours into, and a tank filled to there backs the neck
    /// up until the nozzle clicks off.
    fn pour(&mut self) -> f64 {
        let full = 1e-3 * FUEL;
        let liquid = self.diesel.liquid().value();
        let below = Meters::new((full - liquid) / (TANK_SIZE.0 * TANK_SIZE.2));
        let poured = self.filling.0.pour(&self.filling.1, below, Seconds::new(DT));
        self.filling.2 = poured.into.value();
        let went = poured.into.value() * DT;
        self.diesel.set_liquid(CubicMeters::new((liquid + went).min(full)));
        went
    }

    /// Runs the fuel circuit for a step and gives the share of the fuel the engine asked for that reaches it. The
    /// pick-up draws air once the tank is dry, and what the system takes comes out of the tank.
    fn fuel_step(&mut self, omega: f64) -> f64 {
        let _ = self.pour();
        let air = outside(self.cold);
        // The nozzle stands in the open neck, so the air that the fuel drives out goes past it, whatever blocks the cap.
        if self.filling.2 > 0.0 {
            self.breather.open(&self.diesel, &air);
        } else {
            self.breather.step(&self.diesel, &air, self.cold, Seconds::new(DT));
        }
        let inputs = FuelInputs {
            omega,
            asked: self.asked,
            key: true,
            primer: self.primer,
            starved: self.diesel.starved() || self.diesel.liquid().value() <= DREGS,
            water: self.breather.drawn(&self.diesel),
            tank: self.breather.gauge(),
            fuel: self.cold,
        };
        let took = self.supply.drive(&mut self.fuel, &inputs, Seconds::new(DT)).value();
        let left = (self.diesel.liquid().value() - took).clamp(0.0, 1e-3 * FUEL);
        self.diesel.set_liquid(CubicMeters::new(left));
        let settled = self.fuel.step(Seconds::new(DT)).is_ok_and(|r| r.converged);
        self.reading.settled &= settled;
        self.supply.supply(&self.fuel)
    }

    /// How far its fan, its alternator and its starter have turned, rad, and how fast each is turning now, rad/s.
    /// The bench draws them from this: the fan lags its belt by its clutch, and the starter stands still once the
    /// engine has fired.
    #[must_use]
    pub fn spins(&self) -> [(f64, f64); 3] {
        let omega = self.shaft.1;
        let belt = self.cooling.faults.belt;
        let spin = if belt { PULLEY } else { 0.0 };
        let cranks = if self.cranking && omega < FIRES { RING * omega } else { 0.0 };
        [(self.fanned, self.cooling.fan(omega).0), (self.turned.1, spin * omega), (self.turned.0, cranks)]
    }

    /// Runs the electrics for a step: the starter turns the crank while the key is turned and the engine has not
    /// fired, and the alternator turns on the fan belt's pulley. Gives the torque they put on the crank, N·m, and
    /// whether the circuit settled.
    fn wires_step(&mut self, omega: f64, belt: bool) -> f64 {
        if omega >= FIRES {
            // Its one-way clutch lets go the moment the engine fires, and the key springs back.
            self.cranking = false;
        }
        let engaged = self.cranking && omega < FIRES;
        if let Some(k) = self.wires.net.get_mut(self.wires.key) {
            k.closed = engaged;
        }
        let turning = |angle: f64, rate: f64| PortMotion::Turning {
            angle: Radians::new(angle),
            rate: RadiansPerSecond::new(rate),
        };
        // Each machine keeps its own angle: the starter turns only while it is engaged, and the alternator only while
        // its belt is on, so neither is handed a jump in angle when it takes hold again.
        let spin = if belt { PULLEY } else { 0.0 };
        let cranks = if engaged { RING * omega } else { 0.0 };
        self.turned = (self.turned.0 + cranks * DT, self.turned.1 + spin * omega * DT);
        self.wires.net.set_motion(self.wires.starter, turning(self.turned.0, cranks));
        self.wires.net.set_motion(self.wires.alternator, turning(self.turned.1, spin * omega));
        let settled = self.wires.net.step(Seconds::new(DT)).is_ok_and(|r| r.converged);
        self.reading.settled &= settled;
        let pull = if engaged {
            self.wires.net.get(self.wires.starter).map_or(0.0, |m| RING * m.torque().value())
        } else {
            0.0
        };
        let drags = self.wires.net.get(self.wires.alternator).map_or(0.0, |a| spin * a.torque().value());
        pull + drags
    }

    /// Runs the cooling for a step and gives the block's temperature, K, which is what the engine feels as its water,
    /// and the torque its fan takes at the crank. The machine stands still, so its core has only what its fan draws
    /// through it.
    fn water_step(&mut self, omega: f64) -> (f64, f64) {
        let inputs = CoolingInputs {
            omega,
            heat: self.heat.0,
            cooler: 0.0,
            gas: self.heat.1,
            air: (DVec3::ZERO, KilogramsPerCubicMeter::new(ATMOSPHERE / (287.05 * self.cold.value())), self.cold),
        };
        self.cooling.drive(&mut self.water, &inputs, Seconds::new(DT));
        let settled = self.water.step(Seconds::new(DT)).is_ok_and(|r| r.converged);
        self.reading.settled &= settled;
        let (fan, drag) = self.cooling.fan(omega);
        self.fanned += fan * DT;
        (self.cooling.block(&self.water), drag)
    }

    /// Runs the lubrication for a step and gives the gallery's pressure, Pa, which is what the engine runs its
    /// bearings on. The oil in the sump is taken at the block's temperature, which sets how thick it is.
    fn oil_step(&mut self, (omega, theta): (f64, f64), block: f64) -> f64 {
        let thickness = self.grade.dynamic(block) / self.grade.dynamic(WARM_OIL);
        self.lube.drive(&mut self.sump, (omega, theta), thickness);
        let settled = self.sump.step(Seconds::new(DT)).is_ok_and(|r| r.converged);
        self.reading.settled &= settled;
        self.lube.pressure(&self.sump)
    }

    /// Shows the weigher the lift's pressures and how its rod stands, its tap being on that cylinder.
    fn weigh(&mut self, dt: Seconds) {
        let [_, lift, _, _] = self.oil.rams;
        let Some(c) = self.oil.net.get(lift.cylinder) else { return };
        let (at, speed) = (Meters::new(lift.at), MetersPerSecond::new(lift.speed));
        self.weigher.watch(c.pressures(), at, speed, dt);
    }

    fn read(&mut self) {
        let net = &self.oil.net;
        let bar = |n: Node| 1e-5 * net.potential(n);
        let [p, bank, lifts, legs, line] = self.oil.gauges.map(bar);
        let [main, _] = self.oil.pumps;
        let r = &mut self.reading;
        r.engine = (self.shaft.1 / RPM, self.torque);
        r.pump = (net.get(main).map_or(0.0, |p| 6e4 * p.flow().value()), p, bank);
        r.shares = net.get(self.oil.priority).map_or([0.0; 2], |v| v.flows().map(|q| 6e4 * q.value()));
        r.spools = self.oil.sections.each_ref().map(|s| net.get(s.valve).map_or(0.0, |v| v.spool()));
        r.rams = self.oil.rams.map(|r| (r.at, r.speed));
        r.holds = [lifts, legs];
        let guard = net.get(self.oil.guard).map_or(1.0, |v| v.open());
        r.valves = [guard, net.get(self.oil.check).map_or(0.0, |v| v.open())];
        r.tank = (TANK.0 - 1e3 * self.lost, self.air.share());
        let (rate, energy) = net.get(self.oil.hammer).map_or((0.0, 0.0), |h| (h.rate().value(), h.struck().1.value()));
        r.breaker = (line, rate, energy);
        r.coupling = net.get(self.oil.coupling).map_or((true, 0.0), |c| (c.joined(), c.takes().value()));
        r.slab = (self.slab.depth().value(), self.broken);
        r.bucket = (self.load, self.weigher.weighed().map(|w| w.load.value()));
        let rail = self.supply.pressures(&self.fuel);
        let left = self.diesel.liquid().value();
        r.fuel = (1e3 * left, self.supply.supply(&self.fuel), 1e-5 * rail[1]);
        let water = 1e6 * self.breather.water().value();
        r.fuel_tank = (1e-2 * self.breather.gauge().value(), water, self.breather.blocked);
        let volts = net_volts(&self.wires);
        let (amps, charge) = (starter_amps(&self.wires), battery_charge(&self.wires));
        let ripple = self.wires.net.get(self.wires.alternator).map(Alternator::ripple);
        r.electric = (volts, amps, charge, ripple.map_or(0.0, |p| p.swing.value()));
        let frost = self.cold.to_celsius() < 0.0;
        r.fuel_faults = (self.supply.faults.clogged, self.supply.faults.lift, frost);
        let (block, water) = (self.cooling.block(&self.water), self.cooling.coolant(&self.water));
        let fan = self.cooling.fan(self.shaft.1).0 / RPM;
        r.water = (block - 273.15, water - 273.15, fan);
        let faults = self.cooling.faults;
        r.water_faults = (faults.belt, faults.thermostat, faults.covered);
        let (nozzle, _, poured) = &self.filling;
        r.fill = (6e4 * poured, nozzle.tripped(), 1e3 * nozzle.spilled().value());
        r.oil = (1e-5 * self.lube.pressure(&self.sump), 1e3 * self.lube.sump(&self.sump).value(), self.oiling.0);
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
