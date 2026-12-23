//! The brakes of heavy machines (`coverage-machines.md`, WL and ADT; decision §1058): discs in oil at all their wheels, worked by oil that is
//! stored under pressure, so that they stop with the engine dead, and a parking brake that springs put on and oil lets go.
//!
//! - A gear pump on the crank fills two accumulators, one for each circuit, through a check each. A charging valve sends its oil back to the
//!   tank once the lower of the two is at [`CHARGES`]'s top, and lets it fill them again at the bottom.
//! - Under the pedal two pressure reducers in one housing press the front axle's discs from one accumulator and the rear axles' from the other:
//!   a burst line takes one circuit's brakes and leaves the other's.
//! - The parking brake's discs are on the gearbox's output, so that it holds the wheels through the axles. Its springs hold it on. Oil from
//!   whichever accumulator has more, through a shuttle valve, takes it off while the driver lets it and there is any.
//!
//! They charge to 145 bar, as Caterpillar's 966G and 972G do (testing and adjusting, *Braking
//! system*: 14,500 ± 345 kPa, the warning at 9,000, more than five stops with the engine off). ISO 3450:1996, 7.3, asks for the secondary
//! brake's stop after five full applications, and 7.5 for a parking brake that holds the machine on 20 %.

use kn_net::fluid::{
    Accumulator, Check, DiscPiston, DiscPistonSpec, HYDRAULIC_OIL, Pump, Reducer, Relief, Shuttle, Tank, Unloader,
    Volume,
};
use kn_net::{Domain, Handle, Network, Node};
use kn_net_core::Settings;
use kn_physics::{ExternalKind, ExternalRowId, JointId, RowSide, World};
use kn_units::{
    CubicMeters, CubicMetersPerRadian, CubicMetersPerSecond, Meters, Newtons, NewtonsPerMeter, Pascals, SquareMeters,
};

use crate::Coupled;

/// Its pump's rated speed, rad/s.
const RATED: f64 = 209.4;
/// Where the charging valve starts to charge and where it stops, bar, and the relief behind it.
const CHARGES: [f64; 2] = [115.0, 145.0];
const RELIEF: f64 = 190.0;
/// Below this in either accumulator the cab warns, bar.
const WARNS: f64 = 90.0;
/// The accumulators' precharge, bar.
const PRECHARGE: f64 = 55.0;
/// The most a foot presses the discs with, bar, and how long it takes to go all the way, s.
const PEDAL: f64 = 65.0;
const FOOT: f64 = 0.15;

/// A machine's brakes: its pump, cm³ a turn, each accumulator's gas, m³, the reducers' lands, m², and its discs.
#[derive(Clone, Copy, Debug)]
pub struct BrakeSpec {
    /// The pump.
    pub pump: f64,
    /// The gas.
    pub gas: f64,
    /// The lands.
    pub lands: f64,
    /// Each circuit's pistons, the front axle's and the rear axles', and its torque at its wheels for their force, m.
    pub circuits: [(DiscPistonSpec, f64); 2],
    /// The parking brake's piston, and its torque on the gearbox's output for its springs' force, m.
    pub parks: (DiscPistonSpec, f64),
}

/// Pistons of `area`, m², on `springs`, N, with `clearance`, m, before a pack that gives as `stiffness`, N/m.
#[must_use]
pub const fn pistons(area: f64, springs: f64, clearance: f64, stiffness: f64) -> DiscPistonSpec {
    DiscPistonSpec {
        area: SquareMeters::new(area),
        springs: Newtons::new(springs),
        clearance: Meters::new(clearance),
        stiffness: NewtonsPerMeter::new(stiffness),
    }
}

impl BrakeSpec {
    /// A 16 t loader's. Each wheel has 100 cm² that beat springs of 5 kN over the 1.2 mm of six gaps, six faces 0.15 m out at 0.1 in oil, and four to
    /// one after them in the hub; the gearbox's output eight faces 0.12 m out at 0.11, let go at 54 bar.
    pub const LOADER: Self = Self {
        pump: 8.0,
        gas: 0.5e-3,
        lands: 3e-6,
        circuits: [(pistons(0.02, 1.0e4, 1.2e-3, 8e8), 6.0 * 0.15 * 0.1 * 4.0); 2],
        parks: (pistons(0.007, 3.8e4, 1.5e-3, 8e8), 8.0 * 0.12 * 0.11),
    };
}

/// What the brakes show.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BrakeGauge {
    /// The two accumulators' pressures, bar: the front axle's, the rear axles'.
    pub stored: [f64; 2],
    /// The pressures on the two circuits' discs, bar.
    pub pressed: [f64; 2],
    /// Each circuit's torque at its wheels, all together, N·m, and the most that the parking brake holds the gearbox's output with.
    pub torque: [f64; 2],
    /// The parking brake's.
    pub parks: f64,
    /// Whether the pump is charging them.
    pub charging: bool,
    /// Whether the cab warns of too little pressure.
    pub warns: bool,
}

/// The brakes' oil and its valves.
pub struct Brakes {
    /// The network, with its pump on the crank.
    pub coupled: Coupled<f64>,
    spec: BrakeSpec,
    charger: Handle<Unloader>,
    stores: [Node; 2],
    valves: [Handle<Reducer>; 2],
    axles: [(Node, Handle<DiscPiston>); 2],
    parks: (Handle<Reducer>, Handle<DiscPiston>),
    kept: BrakesKept,
}

/// What of them a save keeps besides the network's.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct BrakesKept {
    /// Where the foot has the pedal, 0 to 1.
    pedal: f64,
    /// The parking brake on the gearbox's output.
    row: ExternalRowId,
}

impl Brakes {
    /// Brakes of `spec` on a machine whose engine turns `crank` and whose gearbox turns `output`, their accumulators still empty. `None` for a
    /// part refused.
    #[must_use]
    pub fn new(world: &mut World, spec: BrakeSpec, [crank, output]: [JointId; 2]) -> Option<Self> {
        let (oil, bar) = (HYDRAULIC_OIL, Pascals::from_bar);
        let mut c = Coupled::new(Network::<f64>::new(Settings::default()));
        let tank = c.net.add_store(0.02, 1.0);
        let sump = c.net.node(Domain::Hydraulic);
        let port = Tank::port(sump, tank, &c.net, SquareMeters::new(0.1), CubicMeters::new(0.03), oil);
        c.net.add(port);
        let line = |c: &mut Coupled<f64>, litres: f64| {
            let node = c.net.node(Domain::Hydraulic);
            c.net.add(Volume::new(node, CubicMeters::new(litres * 1e-3), oil));
            node
        };
        let main = line(&mut c, 0.3);
        let size = CubicMetersPerRadian::from_cc_per_rev(spec.pump);
        let full = CubicMetersPerSecond::new(size.value() * RATED);
        let pump = c.net.add(Pump::new(sump, main, size, 0.88, 0.05, bar(RELIEF), RATED));
        c.link(crank, pump);
        c.net.add(Relief::new(main, sump, bar(RELIEF), full));
        let stores = [line(&mut c, 0.1), line(&mut c, 0.1)];
        for s in stores {
            c.net.add(Accumulator::new(s, CubicMeters::new(spec.gas), bar(PRECHARGE)).isothermal());
            c.net.add(Check::new(main, s, bar(0.5), full));
        }
        let [front, rear] = stores;
        let opens = CHARGES.map(bar);
        let charger = Unloader::new([main, sump, front], opens[1], opens[0], SquareMeters::new(2e-5), oil).and(rear);
        let charger = c.net.add(charger);
        let lands = SquareMeters::new(spec.lands);
        let axle = |c: &mut Coupled<f64>, store, discs| {
            let node = line(c, 0.1);
            let valve = c.net.add(Reducer::new([store, node, sump], lands, oil));
            (valve, (node, c.net.add(DiscPiston::pressed(node, discs))))
        };
        let [(v0, a0), (v1, a1)] = [axle(&mut c, front, spec.circuits[0].0), axle(&mut c, rear, spec.circuits[1].0)];
        let (either, held) = (line(&mut c, 0.05), line(&mut c, 0.05));
        c.net.add(Shuttle::new([front, rear, either], lands, oil));
        let valve = c.net.add(Reducer::new([either, held, sump], lands, oil));
        let discs = c.net.add(DiscPiston::sprung(held, spec.parks.0));
        let row = world.add_external_row(&[on(output)], brake(0.0)).ok()?;
        let kept = BrakesKept { pedal: 0.0, row };
        Some(Self { coupled: c, spec, charger, stores, valves: [v0, v1], axles: [a0, a1], parks: (valve, discs), kept })
    }

    /// The foot that presses `torque`, N·m, out of all the wheels together.
    fn foot(&self, torque: f64) -> f64 {
        // Both circuits have the same pressure, each its own torque for it.
        let [(d0, a0), (d1, a1)] = &self.spec.circuits;
        let per = d0.area.value() * a0 + d1.area.value() * a1;
        let held = d0.springs.value() * 1.08 * a0 + d1.springs.value() * 1.08 * a1;
        if torque > 0.0 { ((torque + held) / per) / (1e5 * PEDAL) } else { 0.0 }
    }

    /// Before the world's step of `h`: his foot asks `torque`, N·m, of all the wheels together, and `parks` puts the parking brake on. Gives
    /// each circuit's torque, N·m.
    pub fn before(&mut self, world: &mut World, output: JointId, (torque, parks): (f64, bool), h: f64) -> [f64; 2] {
        let wants = self.foot(torque);
        let way = h / FOOT;
        self.kept.pedal += (wants.min(1.0) - self.kept.pedal).clamp(-way, way);
        let pressed = Pascals::from_bar(PEDAL * self.kept.pedal);
        for v in self.valves {
            if let Some(v) = self.coupled.net.get_mut(v) {
                v.set(pressed);
            }
        }
        if let Some(v) = self.coupled.net.get_mut(self.parks.0) {
            v.set(Pascals::from_bar(if parks { 0.0 } else { CHARGES[1] }));
        }
        let gauge = self.read();
        let _ = world.set_external_row_sides(self.kept.row, &[on(output)])
            && world.set_external_row(self.kept.row, brake(gauge.parks));
        gauge.torque
    }

    /// What they show.
    #[must_use]
    pub fn read(&self) -> BrakeGauge {
        let net = &self.coupled.net;
        let bar = |n: Node| net.potential(n) / 1e5;
        let clamp = |d: Handle<DiscPiston>| net.get(d).map_or(0.0, |d| d.clamp().value());
        let stored = self.stores.map(bar);
        BrakeGauge {
            stored,
            pressed: self.axles.map(|(n, _)| bar(n)),
            torque: [
                clamp(self.axles[0].1) * self.spec.circuits[0].1,
                clamp(self.axles[1].1) * self.spec.circuits[1].1,
            ],
            parks: clamp(self.parks.1) * self.spec.parks.1,
            charging: net.get(self.charger).is_some_and(|c| !c.unloads()),
            warns: stored.into_iter().any(|p| p < WARNS),
        }
    }

    /// What a save keeps besides the network's.
    #[must_use]
    pub const fn kept(&self) -> BrakesKept {
        self.kept
    }

    /// Takes that up again.
    pub const fn take_up(&mut self, kept: BrakesKept) {
        self.kept = kept;
    }
}

const fn on(output: JointId) -> RowSide {
    RowSide::Joint { joint: output, j: kn_math::DVec3::X }
}

/// A brake that holds with up to `cap` N·m.
const fn brake(cap: f64) -> ExternalKind {
    ExternalKind::Bounded { cap, slope: 0.0, rate: 0.0 }
}
