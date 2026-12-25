//! What the backhoe loader is laid out with besides its hydraulics: its weigher, its fuel, its electrics, its tank and filler neck, its
//! cooling and its lubrication.

use kn_couple_machines::{
    Cooling, CoolingSpec, FuelSpec, FuelSystem, LubeSpec, Lubrication, Neck, Outside, TankAir, WeigherSpec,
};
use kn_engine::friction::{OilGrade, OilPump};
use kn_math::DVec3;
use kn_net::dc::{Alternator, Battery, DcMachine, Saturation, Switch};
use kn_net::fluid::{DIESEL, Fluid};
use kn_net::{Domain, Handle, Network, Node};
use kn_storage::tank::{Tank, TankSpec};
use kn_units::{
    Amps, Coulombs, CubicMeters, CubicMetersPerRadian, Henries, JoulesPerKilogram, JoulesPerKilogramKelvin, Kelvin,
    KilogramsPerCubicMeter, KilogramsPerSecond, Meters, MetersPerSecond, Newtons, Ohms, PascalSeconds, Pascals,
    RadiansPerSecond, SquareMeters, VoltSecondsPerRadian, Watts,
};

use super::{ATMOSPHERE, BATTERY, BURNS, FUEL, G, PICKUP, PINS, RPM, SPEEDS, TANK_SIZE, WARM_OIL, WEIGHTS};

/// Its filler neck: the widest spout its mouth takes, m, the neck's bore, m², and how long the neck is, m.
const NECK: (f64, f64, f64) = (0.032, 0.05, 0.25);
/// How damp the air round it is, 0 to 1 (an ordinary day).
const DAMP: f64 = 0.6;
/// The water it starts at, °C: a machine already at work, as its engine's own warm start says.
const WARM: f64 = 85.0;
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

/// How the machine's payload weigher is set up: the lift's own sizes, what the empty arms and bucket take from its rod,
/// and what its pins and seals take at the speed it weighs at. One kilogram in the bucket is one kilogram on the rod on
/// this bench, where the arms work along the rod's line.
pub(super) fn weigher() -> WeigherSpec {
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
pub(super) fn fuelled(net: &mut Network<f64>) -> FuelSystem {
    let rated = RadiansPerSecond::new(SPEEDS[3] * RPM);
    let spec = FuelSpec::diesel(KilogramsPerSecond::new(BURNS), rated, DIESEL, false, false);
    FuelSystem::lay(net, &spec, DIESEL)
}

/// The bus's volts.
pub(super) fn net_volts(wires: &Electrics) -> f64 {
    wires.net.get(wires.battery).map_or(0.0, |b| b.terminal_voltage().value())
}

/// What the starter draws, A.
pub(super) fn starter_amps(wires: &Electrics) -> f64 {
    wires.net.get(wires.starter).map_or(0.0, |m| m.current().value().abs())
}

/// How much charge is left in the battery, 0 to 1.
pub(super) fn battery_charge(wires: &Electrics) -> f64 {
    wires.net.get(wires.battery).map_or(0.0, Battery::state_of_charge)
}

/// Its electrics laid in their own circuit: the battery, the key, the starter and the alternator.
pub(super) struct Electrics {
    pub(super) net: Network<f64>,
    pub(super) live: Node,
    pub(super) battery: Handle<Battery>,
    pub(super) key: Handle<Switch>,
    pub(super) starter: Handle<DcMachine>,
    pub(super) alternator: Handle<Alternator>,
}

/// Its electrics: a 12 V battery, a key to a series starter through its ring gear, and an alternator on the fan
/// belt's pulley holding the bus at 14.4 V (`kn_net::dc`'s own regulator).
pub(super) fn electrics() -> Electrics {
    let mut net = Network::<f64>::default();
    let live = net.node(Domain::Electric);
    let turned = net.node(Domain::Electric);
    let amp_hours = Coulombs::from_amp_hours(BATTERY.0);
    let battery = net.add(Battery::lead_acid(live, Node::REFERENCE, 6, Ohms::new(BATTERY.1), amp_hours));
    let key = net.add(Switch::new(live, turned));
    let starter = net.add(crate::machines::specs::starter(turned));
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
pub(super) fn tank() -> (Tank, TankAir) {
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
pub(super) fn neck() -> Neck {
    Neck {
        mouth: Meters::new(NECK.0),
        bore: SquareMeters::new(0.25 * core::f64::consts::PI * NECK.1 * NECK.1),
        rise: Meters::new(NECK.2),
    }
}

/// The air round the machine at `day`.
pub(super) fn outside(day: Kelvin) -> Outside {
    Outside { pressure: Pascals::new(ATMOSPHERE), temperature: day, humidity: DAMP }
}

/// Its cooling: a pump and a fan on the crank, a wax thermostat, a radiator and a closed header.
pub(super) fn cooled(net: &mut Network<f64>) -> Option<Cooling> {
    let rated = RadiansPerSecond::new(SPEEDS[3] * RPM);
    let spec = CoolingSpec::diesel(Watts::new(HEAT), rated)?;
    Some(Cooling::lay(net, &spec, Kelvin::from_celsius(WARM)?))
}

/// Its lubrication: a gear pump on the crank through a filter to the gallery, the bearings leaking back to the sump,
/// laid to its engine's own pump law (`four_five`: 4 bar at 2,200 r/min, relieving at 5 bar) and its 15W-40.
pub(super) fn lubricated(net: &mut Network<f64>) -> Lubrication {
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
