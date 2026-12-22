//! The level-of-detail manager over the site, and the traffic it keeps at the statistical level: a thousand pickups and
//! trucks on a ring road round the site (`lod.md` §2, §3).
//!
//! The manager ranks all of them with the ten vehicles 60 times a second from where the player stands, and holds each at
//! the tier its rank and the frame's work units allow. The ten are stepped in full here whatever it answers, since G1
//! measures the frame with all ten at full detail; [`Held`] shows what it would have held them at. The ring road
//! passes no nearer than 340 m, past the statistical band's edge, so its traffic is rightly statistical throughout.

use kn_lod_core::{PinMask, SIM_BUDGET_WU, SimEntityId, SimLod, TierCosts, WorkUnits};
use kn_lod_manager::{Inputs, Kept, Manager, Seen};
use kn_lod_systems::{Against, Archetype, Drive, Driver, EngineMap, Ring, StatAgent, StatWorld, Stranded};
use kn_math::{DVec3, det};
use kn_physics::World;
use kn_units::{
    Amps, Coulombs, JoulesPerKelvin, JoulesPerKilogram, Kelvin, KilogramMetersSquared, Kilograms,
    KilogramsPerCubicMeter, KilogramsPerSecond, Meters, MetersPerSecond, MetersPerSecondSquared, NewtonMeters, Radians,
    RadiansPerSecond, Seconds, SquareMeters, Volts, WattsPerKelvin,
};

use super::vehicles::Vehicle;

/// Statistical vehicles, in [`LANES`] lanes.
const TRAFFIC: u32 = 1_000;
const LANES: u32 = 4;
/// The ring road: its length, m, a circle about [`CENTRE`]; its surveyed heights' spacing, m, and how high it rises
/// over how many hills.
const RING: usize = 200;
const SURVEYED: f64 = 100.0;
const HILLS: (f64, f64) = (15.0, 5.0);
const CENTRE: DVec3 = DVec3::new(2_800.0, 0.0, 100.0);
/// The traffic's entities are numbered from here, past the vehicles'.
const FIRST: u64 = 1_000;
/// Steps between evaluations: 60 Hz.
const EVERY: u64 = 4;
/// A full vehicle's cost a frame, work units: the share of the 32,000 that leaves ten of them a little over half the
/// frame (§3.1's physics, traction, machines and networks); reduced a third, lumped a twentieth, statistical one, and
/// one change's cost, `lod.md` §4.1's 300 for a pickup.
const FULL: u64 = 1_800;
const CHANGE: u64 = 300;
/// A diesel's lower heating value, J/kg, and a Willans line for the traffic's engines (Heywood, *Internal Combustion
/// Engine Fundamentals*, §15.6): the indicated efficiency and the friction torque, N·m.
const LHV: f64 = 42.8e6;
const WILLANS: (f64, f64) = (0.42, 30.0);

/// How many entities the manager holds at each tier, finest first, and the work units they come to.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Held {
    /// The ten vehicles, by tier.
    pub vehicles: [usize; 5],
    /// The traffic, by tier.
    pub traffic: [usize; 5],
    /// The tiers changed so far.
    pub changes: u64,
}

/// One statistical vehicle's state as a save keeps it: its id, kind and lane; its place, speed, fuel, charge, engine's
/// temperature, odometer, hours and wheel's angle; its gear; whether it is out of fuel; and its last step's tick.
pub(super) type KeptAgent = ([u32; 3], [f64; 8], u8, bool, u64);
/// What a save keeps of the tiers: each entity's id, tier, last change and prepared tier; the traffic; the changes.
pub(super) type KeptTiers = (Vec<(u64, usize, u64, usize)>, Vec<KeptAgent>, u64);

/// The manager and its traffic.
pub(super) struct Tiers {
    manager: Manager,
    traffic: StatWorld,
    changes: u64,
}

/// An engine map on the Willans line with `most` N·m from idle to 420 rad/s.
fn engine(most: f64) -> Option<EngineMap> {
    let speeds = [75.0, 200.0, 420.0];
    let flow = |w: f64, t: f64| KilogramsPerSecond::new(w * (t + WILLANS.1) / (WILLANS.0 * LHV));
    let fuel: Vec<_> = speeds.iter().flat_map(|&w| [flow(w, 0.0), flow(w, most)]).collect();
    EngineMap::new(&speeds.map(RadiansPerSecond::new), &[NewtonMeters::new(most); 3], 2, &fuel)
}

/// A 2.5 t pickup, or a 15 t truck: typical figures of each class (rolling resistance and drag area as Gillespie,
/// *Fundamentals of Vehicle Dynamics*, ch. 4, gives them for light trucks and tractor-trailers).
pub(crate) fn kind(heavy: bool) -> Option<Archetype> {
    let pick = |light: f64, truck: f64| if heavy { truck } else { light };
    let axle = pick(3.73, 4.1);
    Some(Archetype {
        mass: Kilograms::new(pick(2_500.0, 15_000.0)),
        tank: None,
        against: Against::Road,
        drive: Drive::Gears,
        wheels: KilogramMetersSquared::new(pick(6.0, 60.0)),
        flywheel: KilogramMetersSquared::new(pick(0.4, 3.0)),
        rolling: pick(0.012, 0.007),
        drag_area: SquareMeters::new(pick(1.0, 6.0)),
        radius: Meters::new(pick(0.38, 0.5)),
        gears: [4.17, 2.34, 1.52, 1.14, 0.87, 0.69].iter().map(|g| g * axle).collect(),
        efficiency: 0.92,
        engine: engine(pick(500.0, 2_000.0))?,
        braking: MetersPerSecondSquared::new(6.0),
        length: Meters::new(pick(5.5, 16.0)),
        heat_value: JoulesPerKilogram::new(LHV),
        charging: Amps::new(60.0),
        alternator: 0.55,
        bus: Volts::new(14.0),
        drawn: Amps::new(25.0),
        capacity: Coulombs::from_amp_hours(70.0),
        heating: JoulesPerKelvin::new(120e3),
        to_coolant: 0.3,
        cooling: (WattsPerKelvin::new(50.0), WattsPerKelvin::new(1_500.0)),
        thermostat: Kelvin::from_celsius(90.0)?,
        driver: Driver {
            desired: MetersPerSecond::new(pick(25.0, 22.0)),
            headway: Seconds::new(1.5),
            standstill: Meters::new(2.0),
            accel: MetersPerSecondSquared::new(1.0),
            brake: MetersPerSecondSquared::new(1.5),
        },
    })
}

/// The ring road, its hills even round it.
fn ring() -> Option<Ring> {
    let n = f64::from(u32::try_from(RING).ok()?);
    let rise = |k: f64| HILLS.0 * det::sin(core::f64::consts::TAU * HILLS.1 * k / n);
    let heights: Vec<Meters> = (0u32..).take(RING).map(|k| Meters::new(rise(f64::from(k)))).collect();
    Ring::new(Meters::new(SURVEYED), &heights)
}

/// The traffic: one truck in five, spread evenly over the lanes, each at its lane's speed. An empty road where a kind
/// cannot be built.
fn traffic() -> Option<StatWorld> {
    let ring = ring()?;
    let length = ring.length().value();
    let ambient = Kelvin::STANDARD_AMBIENT;
    let mut world = StatWorld::new(ring, vec![kind(false)?, kind(true)?], KilogramsPerCubicMeter::new(1.2), ambient);
    let per_lane = TRAFFIC / LANES;
    for id in 0..TRAFFIC {
        let (lane, place) = (id % LANES, id / LANES);
        let agent = StatAgent {
            id,
            archetype: u32::from(id % 5 == 0),
            lane,
            at: Meters::new(length * f64::from(place) / f64::from(per_lane)),
            speed: MetersPerSecond::new(20.0),
            fuel: Kilograms::new(50.0),
            charge: Coulombs::from_amp_hours(60.0),
            engine: ambient,
            odometer: Meters::new(0.0),
            hours: Seconds::new(0.0),
            wheel: Radians::new(0.0),
            gear: 0,
            stranded: Stranded::No,
            last: 0,
        };
        world.add(agent)?;
    }
    Some(world)
}

/// A place in whole millimetres.
fn millimetres(p: DVec3) -> [i64; 3] {
    p.to_array().map(whole)
}

/// A length in m as whole millimetres, or none for one no map holds.
fn whole(m: f64) -> i64 {
    let size = i64::try_from(crate::weather::scenario::whole((m * 1e3).abs())).unwrap_or(0);
    if m < 0.0 { -size } else { size }
}

impl Tiers {
    /// The manager over `n` vehicles, all at full detail, and the traffic. `None` where the traffic cannot be built.
    pub(super) fn new(n: usize) -> Option<Self> {
        let w = WorkUnits;
        let costs = TierCosts([w(FULL), w(FULL / 3), w(FULL / 20), w(1), w(0)]);
        let mut manager = Manager::new(SIM_BUDGET_WU);
        for id in (0u64..).take(n) {
            manager.add(SimEntityId(id), (costs, w(CHANGE)), SimLod::Full);
        }
        for id in 0..u64::from(TRAFFIC) {
            manager.add(SimEntityId(FIRST + id), (costs, w(CHANGE)), SimLod::Statistical);
        }
        Some(Self { manager, traffic: traffic()?, changes: 0 })
    }

    /// Step `step`: the traffic whose turn it is, and on every fourth the manager's evaluation of `vehicles` in `world`
    /// and of the traffic, seen from `player`, whose own vehicle is the first.
    pub(super) fn step(&mut self, step: u64, world: &World, vehicles: &[Vehicle], player: DVec3) {
        self.traffic.tick(step);
        if !step.is_multiple_of(EVERY) {
            return;
        }
        let mut inputs = Vec::with_capacity(vehicles.len() + self.traffic.agents().len());
        for (id, v) in (0u64..).zip(vehicles) {
            let (Some(pose), Some((velocity, _))) = (world.pose(v.body), world.velocity(v.body)) else { continue };
            let to = (player - pose.position).normalize_or_zero();
            let seen = Seen {
                position: millimetres(pose.position),
                radius: whole(0.5 * v.size.length()).unsigned_abs(),
                closing: whole(velocity.dot(to)),
                in_frustum: true,
                working: v.working,
            };
            let pins = if id == 0 { PinMask::PLAYER_OCCUPIED } else { PinMask::NONE };
            inputs.push((SimEntityId(id), Inputs { seen, pins, route: false, asleep: false }));
        }
        let radius = self.traffic.ring().length().value() / core::f64::consts::TAU;
        for a in self.traffic.agents() {
            let turn = a.at.value() / radius;
            let at = CENTRE + DVec3::new(radius * det::cos(turn), 0.0, radius * det::sin(turn));
            let seen = Seen { position: millimetres(at), radius: 3_000, closing: 0, in_frustum: true, working: false };
            let id = SimEntityId(FIRST + u64::from(a.id));
            inputs.push((id, Inputs { seen, pins: PinMask::NONE, route: true, asleep: false }));
        }
        let done = self.manager.evaluate(step, millimetres(player), &inputs);
        self.changes += u64::try_from(done.taken.len()).unwrap_or(0);
        for (id, tier) in done.prefetch {
            self.manager.prepared(id, tier);
        }
    }

    /// What the manager holds.
    pub(super) fn held(&self) -> Held {
        let mut held = Held { changes: self.changes, ..Held::default() };
        for k in self.manager.kept() {
            let counts = if k.id.0 < FIRST { &mut held.vehicles } else { &mut held.traffic };
            if let Some(c) = counts.get_mut(k.tier.index()) {
                *c += 1;
            }
        }
        held
    }

    /// Adds the tiers and the traffic to a hash.
    pub(super) fn mix(&self, h: &mut crate::Hasher) {
        for k in self.manager.kept() {
            h.u64(k.id.0);
            h.u64(u64::try_from(k.tier.index()).unwrap_or(0));
            h.u64(k.since);
        }
        h.u64(self.traffic.hash());
        h.u64(self.changes);
    }

    /// What a save keeps.
    pub(super) fn kept(&self) -> KeptTiers {
        let entity = |k: Kept| (k.id.0, k.tier.index(), k.since, k.prepared.index());
        let agent = |a: &StatAgent| {
            let state = [
                a.at.value(),
                a.speed.value(),
                a.fuel.value(),
                a.charge.value(),
                a.engine.value(),
                a.odometer.value(),
                a.hours.value(),
                a.wheel.value(),
            ];
            ([a.id, a.archetype, a.lane], state, a.gear, a.stranded == Stranded::NoFuel, a.last)
        };
        (
            self.manager.kept().into_iter().map(entity).collect(),
            self.traffic.agents().iter().map(agent).collect(),
            self.changes,
        )
    }

    /// Takes back what [`Tiers::kept`] gave. `None`, and nothing taken, where it is not such a save.
    pub(super) fn restore(&mut self, (entities, agents, changes): KeptTiers) -> Option<()> {
        let tier = |i: usize| SimLod::ALL.get(i).copied();
        let entities = entities
            .into_iter()
            .map(|(id, t, since, p)| Some(Kept { id: SimEntityId(id), tier: tier(t)?, since, prepared: tier(p)? }))
            .collect::<Option<Vec<_>>>()?;
        let mut traffic = StatWorld::new(
            ring()?,
            vec![kind(false)?, kind(true)?],
            KilogramsPerCubicMeter::new(1.2),
            Kelvin::STANDARD_AMBIENT,
        );
        for ([id, archetype, lane], [at, speed, fuel, charge, engine, odometer, hours, wheel], gear, dry, last) in
            agents
        {
            traffic.add(StatAgent {
                id,
                archetype,
                lane,
                at: Meters::new(at),
                speed: MetersPerSecond::new(speed),
                fuel: Kilograms::new(fuel),
                charge: Coulombs::new(charge),
                engine: Kelvin::new(engine)?,
                odometer: Meters::new(odometer),
                hours: Seconds::new(hours),
                wheel: Radians::new(wheel),
                gear,
                stranded: if dry { Stranded::NoFuel } else { Stranded::No },
                last,
            })?;
        }
        if !self.manager.restore(&entities) {
            return None;
        }
        (self.traffic, self.changes) = (traffic, changes);
        Some(())
    }
}
