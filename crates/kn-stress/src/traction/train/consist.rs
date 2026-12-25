//! C3's train on its yard: built, stepped frame by frame and read.

use std::time::Instant;

use kn_couple_traction::{Coupler, Hitch, Rails, Wheelset};
use kn_math::DVec3;
use kn_physics::{BodyId, Quicker, Settings, World};
use kn_rail::coupler::{Draft, Knuckle, TYPE_E};
use kn_rail::creep::{Adhesion, Railhead};
use kn_rail::table::ContactTable;
use kn_rail_network::Network;
use kn_units::{Meters, Newtons, NewtonsPerMeter};

use super::brake::Air;
use super::profile::table;
use super::vehicle::{Design, LOCOMOTIVE, Laid, Vehicle, WAGON, add};
use super::yard::{CLEAR, CREST, Yard};
use crate::Hasher;
use crate::save::{Whole, part};

/// The speed it runs through the ladder at, m/s: 60 km/h.
pub const SPEED: f64 = 60.0 / 3.6;
/// A knuckle pair's free slack each way (`rail.md` §5.2: 12–38 mm a pair).
const SLACK: f64 = 0.025;
/// A coupler's shank: a steel bar 150 by 120 mm over 0.6 m, `E A / L` with `E` 210 GPa.
const SHANK: f64 = 210.0e9 * 0.15 * 0.12 / 0.6;

/// A frame's time, ms.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Split {
    /// The traction's own share: the wheelsets' and couplers' rows set and read, the hoses followed and the brakes'
    /// rigging applied.
    pub traction: f64,
    /// The whole frame: that, the world's step and the brake network's.
    pub total: f64,
}

/// Where the train stands.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Reading {
    /// Time since the start, s.
    pub time: f64,
    /// The leading body's speed along the track, m/s.
    pub speed: f64,
    /// When the emergency valve opened, s.
    pub emergency: Option<f64>,
    /// The leading and the last vehicle's brake pipe, Pa over the atmosphere.
    pub pipe: (f64, f64),
    /// The leading and the last vehicle's brake cylinder.
    pub cylinder: (f64, f64),
    /// The largest pull or push any coupler has carried, N (a push negative).
    pub peak: (f64, f64),
    /// Whether a knuckle has sheared.
    pub broken: bool,
    /// Whether every wheelset is on the straight route (none on a siding).
    pub on_route: bool,
    /// Whether a row could not be set or the brake network failed to solve.
    pub fault: bool,
}

/// C3's train on its yard.
pub struct Train {
    world: World,
    yard: Yard,
    table: ContactTable,
    head: Adhesion,
    flange: Adhesion,
    vehicles: Vec<Vehicle>,
    couplers: Vec<Coupler>,
    air: Air,
    dt: f64,
    reading: Reading,
    /// Where setting and reading the wheelsets is the quicker.
    before: Quicker,
    after: Quicker,
}

impl Train {
    /// Two locomotives and `wagons` wagons on the approach at [`SPEED`], released. `None` if a part cannot be built.
    #[must_use]
    pub fn new(wagons: u32) -> Option<Self> {
        let table = table()?;
        let lift = table.at(Meters::new(0.0)).lift.value();
        let mut world = World::new(Settings::default());
        // Three hundred bodies on wheels, bogies and couplers are one sparse machine (decisions §1426).
        world.set_machine_solver(true);
        let dt = world.settings().step.value();
        let mut designs = vec![LOCOMOTIVE, LOCOMOTIVE];
        designs.extend((0..wagons).map(|_| WAGON));
        let yard = Yard::new(Meters::new(designs.iter().map(|d| d.length).sum()))?;
        let front = yard.before.value() - CLEAR;
        let (mut vehicles, mut mid, mut last) = (Vec::new(), front, 0.0);
        for d in &designs {
            mid -= 0.5 * (last + d.length);
            last = d.length;
            let laid = Laid { network: &yard.network, edge: yard.approach, mid, speed: SPEED, lift };
            vehicles.push(add(&mut world, d, &laid)?);
        }
        let couplers = couple(&mut world, &vehicles, &designs)?;
        let air = Air::new(&designs, dt)?;
        let (head, flange) = (Railhead::Dry.adhesion(), Railhead::FlangeDry.adhesion());
        let reading = Reading { speed: SPEED, on_route: true, ..Reading::default() };
        let mut train = Self {
            world,
            yard,
            table,
            head,
            flange,
            vehicles,
            couplers,
            air,
            dt,
            reading,
            before: Quicker::default(),
            after: Quicker::default(),
        };
        train.read();
        Some(train)
    }

    /// One 60 fps frame: four steps, timed.
    pub fn frame(&mut self) -> Split {
        // Not all of it on the pool's threads: the world's step then takes the threads that suit it and keeps them awake
        // (`kn_physics`, `pool.rs`), which it cannot do for a caller that has chosen them.
        let mut split = Split::default();
        for _ in 0..4 {
            let s = self.step();
            split.traction += s.traction;
            split.total += s.total;
        }
        split
    }

    /// One step, timed.
    pub fn step(&mut self) -> Split {
        let start = Instant::now();
        let rails = Rails { network: &self.yard.network, table: &self.table, head: self.head, flange: self.flange };
        let mut fine = true;
        for (k, v) in self.vehicles.iter_mut().enumerate() {
            self.air.apply(k, &mut v.sets);
        }
        let mut sets: Vec<&mut Wheelset> = self.vehicles.iter_mut().flat_map(|v| &mut v.sets).collect();
        let world = &mut self.world;
        fine &= self.before.run(|| Wheelset::prepare_all(world, &mut sets, &rails));
        for c in &mut self.couplers {
            fine &= c.prepare(&mut self.world);
        }
        let prepared = start.elapsed().as_secs_f64();
        self.world.step();
        let stepped = start.elapsed().as_secs_f64();
        let mut sets: Vec<&mut Wheelset> = self.vehicles.iter_mut().flat_map(|v| &mut v.sets).collect();
        let world = &self.world;
        self.after.run(|| Wheelset::finish_all(world, &mut sets));
        for s in sets {
            s.wear_track(&mut self.yard.network);
        }
        for c in &mut self.couplers {
            c.finish(&self.world);
        }
        let finished = start.elapsed().as_secs_f64();
        fine &= self.air.step(&self.couplers);
        let total = start.elapsed().as_secs_f64();
        self.reading.fault |= !fine;
        self.reading.time += self.dt;
        self.read();
        if self.reading.emergency.is_none() && self.on_grade() {
            self.air.emergency();
            self.reading.emergency = Some(self.reading.time);
        }
        Split { traction: (prepared + finished - stepped) * 1e3, total: total * 1e3 }
    }

    /// Whether the last wheelset is past the run-out's vertical curve.
    fn on_grade(&self) -> bool {
        let last = self.vehicles.last().and_then(|v| v.sets.last()).map(Wheelset::cursor);
        last.is_some_and(|c| c.edge == self.yard.runout && c.station.value() > CREST)
    }

    fn read(&mut self) {
        let r = &mut self.reading;
        if let Some(first) = self.vehicles.first() {
            let tangent = first.sets.first().map_or(DVec3::X, |s| {
                let edge = self.yard.network.edge(s.cursor().edge);
                edge.map_or(DVec3::X, |e| DVec3::from(e.frame(s.cursor().station).tangent))
            });
            r.speed = self.world.velocity(first.body).map_or(0.0, |v| v.0.dot(tangent));
        }
        let ends = (self.air.pressures(0), self.air.pressures(self.vehicles.len().saturating_sub(1)));
        if let (Some(a), Some(b)) = ends {
            (r.pipe, r.cylinder) = ((a.0, b.0), (a.1, b.1));
        }
        for c in &self.couplers {
            let pull = c.pull().value();
            r.peak = (r.peak.0.max(pull), r.peak.1.min(pull));
            r.broken |= c.broken();
        }
        let (approach, runout) = (self.yard.approach, self.yard.runout);
        r.on_route &= self.vehicles.iter().flat_map(|v| &v.sets).all(|s| {
            let e = s.cursor().edge;
            e == approach || e == runout || self.yard.main(e)
        });
    }

    /// Where it stands.
    #[must_use]
    pub const fn reading(&self) -> Reading {
        self.reading
    }

    /// The world it runs in, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// Its wheelsets' bodies, to draw their wheels.
    #[must_use]
    pub fn axles(&self) -> Vec<BodyId> {
        self.vehicles.iter().flat_map(|v| &v.sets).map(|s| s.axle().body).collect()
    }

    /// The two locomotives' wheelsets, each driven by a motor of its own.
    #[must_use]
    pub fn driven(&self) -> Vec<BodyId> {
        self.vehicles.iter().take(2).flat_map(|v| &v.sets).map(|s| s.axle().body).collect()
    }

    /// The track it runs on, to draw.
    #[must_use]
    pub const fn network(&self) -> &Network {
        &self.yard.network
    }

    /// The leading body's position, m.
    #[must_use]
    pub fn front(&self) -> DVec3 {
        let body = self.vehicles.first().map(|v| v.body);
        body.and_then(|b| self.world.pose(b)).map_or(DVec3::ZERO, |p| p.position)
    }

    /// Bodies, joints and wheelsets.
    #[must_use]
    pub fn size(&self) -> (usize, usize, usize) {
        let sets = self.vehicles.iter().map(|v| v.sets.len()).sum();
        (self.world.bodies().count(), self.world.joint_count(), sets)
    }

    /// The world's and the brake network's state as one hash.
    #[must_use]
    pub fn hash(&self) -> u64 {
        let mut h = Hasher::default();
        h.world(&self.world);
        h.network(self.air.net());
        h.finish()
    }
}

/// A train's save as read back: its world's bytes, its vehicles and couplers, its brake, its
/// reading and its track.
type Kept = (Vec<u8>, Vec<Vehicle>, Vec<Coupler>, super::brake::Kept, Reading, Network);

impl Whole for Train {
    fn frame(&mut self) {
        let _ = Self::frame(self);
    }

    fn hash(&self) -> u64 {
        Self::hash(self)
    }

    /// The train's save, its track with it, whose switches and rails it can harm: its wheels' contact table and its
    /// rails' heads are its design's.
    fn save(&self) -> Result<Vec<u8>, String> {
        let world = self.world.save().map_err(|e| format!("saving the world: {e}"))?;
        part::write(
            &(world, &self.vehicles, &self.couplers, self.air.save()?, self.reading, &self.yard.network),
            "the train",
        )
    }

    fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (world, vehicles, couplers, air, reading, network): Kept = part::read(bytes, "the train")?;
        part::same("the vehicles", vehicles.len(), self.vehicles.len())?;
        part::same("the couplers", couplers.len(), self.couplers.len())?;
        self.world = World::restore(&world).map_err(|e| format!("reading the world: {e}"))?;
        self.air.load(air)?;
        (self.vehicles, self.couplers, self.reading) = (vehicles, couplers, reading);
        self.yard.network = network;
        Ok(())
    }
}

/// AAR knuckles between neighbouring vehicles, front first, with `rail.md` §5.2's draft gear.
pub(crate) fn couple(world: &mut World, vehicles: &[Vehicle], designs: &[Design]) -> Option<Vec<Coupler>> {
    let gear =
        Draft { preload: Newtons::new(100e3), solid: Newtons::new(2.0e6), stroke: Meters::new(0.082), returned: 0.30 };
    let knuckle = Knuckle { slack: Meters::new(SLACK), gear, shear: TYPE_E };
    vehicles
        .windows(2)
        .zip(designs.windows(2))
        .map(|(pair, kinds)| {
            let ([ahead, behind], [front, back]) = (pair, kinds) else { return None };
            let ends = [
                Hitch { body: behind.body, point: DVec3::X * back.reach() },
                Hitch { body: ahead.body, point: DVec3::X * -front.reach() },
            ];
            Coupler::new(world, ends, knuckle, NewtonsPerMeter::new(SHANK)).ok()
        })
        .collect()
}
