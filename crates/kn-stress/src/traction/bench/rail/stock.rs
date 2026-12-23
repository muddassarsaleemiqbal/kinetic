//! What every station runs: vehicles on a rail network in a world, a step of them, and what their wheels show.

use kn_align::{Piece, Plan, Pose};
use kn_couple_traction::{Buffered, Coupler, Rails, Wheelset};
use kn_math::DVec3;
use kn_physics::{BodyId, World};
use kn_rail::creep::{Adhesion, Railhead};
use kn_rail::table::ContactTable;
use kn_rail_network::{Cursor, Edge, EdgeId, Network};
use kn_units::{Meters, MetersPerSecond, Radians};

use crate::traction::train::vehicle::Vehicle;

/// Standard gauge, m.
const GAUGE: f64 = 1.435;

/// Vehicles on their track.
pub(super) struct Stock {
    pub world: World,
    pub network: Network,
    pub table: ContactTable,
    pub vehicles: Vec<Vehicle>,
    pub couplers: Vec<Coupler>,
    /// Its screw couplings between side buffers.
    pub screws: Vec<Buffered>,
    /// The gauge face's friction.
    pub flange: Adhesion,
}

/// A level edge from `(x, z)` heading `heading`, `pieces` long.
pub(super) fn level(network: &mut Network, (x, z, heading): (f64, f64, f64), pieces: &[Piece]) -> Option<EdgeId> {
    let pose = Pose { x: Meters::new(x), z: Meters::new(z), heading: Radians::new(heading) };
    let plan = Plan::new(pose, pieces)?;
    Some(network.add(Edge::level(plan, Meters::new(0.0), 0.0, Meters::new(GAUGE))?))
}

/// What a wheel shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Shown {
    /// Its side force outward and its load, N.
    pub side: f64,
    pub load: f64,
}

impl Stock {
    /// The vehicles on `network` in `world`, on dry gauge faces.
    pub fn new(world: World, network: Network, table: ContactTable, vehicles: Vec<Vehicle>) -> Self {
        let flange = Railhead::FlangeDry.adhesion();
        Self { world, network, table, vehicles, couplers: Vec::new(), screws: Vec::new(), flange }
    }

    /// One step, the rail head under each wheelset as `head` says. False where a row could not be set.
    pub fn step(&mut self, head: impl Fn(Cursor) -> Adhesion) -> bool {
        let mut fine = true;
        let (network, table, flange) = (&self.network, &self.table, self.flange);
        let rails = |at: Cursor| Rails { network, table, head: head(at), flange };
        for v in &mut self.vehicles {
            fine &= v.stand(&mut self.world, rails);
            fine &= v.prepare(&mut self.world);
        }
        for c in &mut self.couplers {
            fine &= c.prepare(&mut self.world);
        }
        for c in &mut self.screws {
            fine &= c.prepare(&mut self.world);
        }
        self.world.step();
        for s in self.vehicles.iter_mut().flat_map(|v| v.sets.iter_mut()) {
            s.finish(&self.world);
            s.wear_track(&mut self.network);
        }
        for v in &mut self.vehicles {
            v.finish(&self.world);
        }
        for c in &mut self.couplers {
            c.finish(&self.world);
        }
        for c in &mut self.screws {
            c.finish(&self.world);
        }
        fine
    }

    /// Every wheelset, leading first.
    pub fn sets(&self) -> impl Iterator<Item = &Wheelset> {
        self.vehicles.iter().flat_map(|v| &v.sets)
    }

    /// The wheelsets' bodies.
    pub fn axles(&self) -> Vec<BodyId> {
        self.sets().map(|s| s.axle().body).collect()
    }

    /// How many wheelsets have derailed.
    pub fn derailed(&self) -> usize {
        self.sets().filter(|s| s.derailed()).count()
    }

    /// The leading body's centre and its speed.
    pub fn front(&self) -> (DVec3, MetersPerSecond) {
        let body = self.vehicles.first().map(|v| v.body);
        let at = body.and_then(|b| self.world.pose(b)).map_or(DVec3::ZERO, |p| p.position);
        let speed = body.and_then(|b| self.world.velocity(b)).map_or(0.0, |v| v.0.length());
        (at, MetersPerSecond::new(speed))
    }

    /// The track's point, lateral and up under `set`.
    pub fn track(&self, set: &Wheelset) -> Option<[DVec3; 3]> {
        let c = set.cursor();
        let f = self.network.edge(c.edge)?.frame(c.station);
        Some([DVec3::from(f.position.map(Meters::value)), DVec3::from(f.lateral), DVec3::from(f.up)])
    }

    /// How far `set` stands towards the track's lateral, m.
    pub fn shift(&self, set: &Wheelset) -> Option<f64> {
        let [point, lateral, _] = self.track(set)?;
        Some((self.world.pose(set.axle().body)?.position - point).dot(lateral))
    }

    /// The left and right wheels of `set`: the side force pressing each outward on its rail, and its load.
    pub fn wheels(&self, set: &Wheelset) -> Option<[Shown; 2]> {
        let [_, lateral, up] = self.track(set)?;
        let [left, right] = set.pushes();
        let shown = |push: DVec3, side: f64| Shown { side: -side * push.dot(lateral), load: push.dot(up) };
        Some([shown(left, 1.0), shown(right, -1.0)])
    }
}
