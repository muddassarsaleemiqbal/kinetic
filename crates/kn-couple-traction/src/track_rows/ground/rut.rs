//! The rut a track's stations leave where the soil yielded under them.

use kn_physics::World;
use kn_terrain::{Commit, remembered, rut_edits};
use kn_terrain_contact::{PatchCommit, SurfaceClass};
use kn_terrain_world::{UNIT, World as Ground};
use kn_units::{Meters, Pascals};

use super::press::GroundTrack;

impl GroundTrack {
    /// After the step ([`Self::finish`]): the rut each station's cell that stands on its floor leaves on `ground` where
    /// the soil yielded,
    /// as the terrain's commits, and nothing where it held.
    ///
    /// The soil holds a station rigid until it yields (`super`), so the depth the station's bottom reached past the
    /// floor of the step's road is the soil's give: its cell is pressed that much under the floor, no deeper than the
    /// bedrock, and each of its ground's cells remembers the virgin pressure at the depth its floor reached
    /// ([`kn_terrain::remembered`]), no more than the soil's bearing capacity.
    #[must_use]
    pub fn commits(&mut self, world: &World, ground: &Ground) -> Vec<Commit> {
        let Some(pose) = world.pose(self.track.gear.frame) else { return Vec::new() };
        let width = self.track.plate.width;
        let mut edits = Vec::new();
        for (station, found) in self.track.stations.iter().zip(&self.found) {
            let Some(found) = found.filter(|f| f.sample.surface_class != SurfaceClass::Rigid) else { continue };
            let bottom = pose.transform_point(station.local);
            let n = found.road.normal;
            // A station clear of its floor presses nothing.
            let past = (found.road.point - bottom).dot(n);
            if past < -UNIT.value() {
                continue;
            }
            let give = past.max(0.0) / n.y.max(1e-6);
            let rock = found.sample.surface_height.value() - found.sample.bedrock_clearance.value();
            let road = found.road.point.y;
            let floor = (road - give).max(rock);
            // Nothing to press where the soil held and no ground under the cell stands over the floor.
            let highest = found.sample.point_heights.iter().map(|h| h.value()).fold(f64::NEG_INFINITY, f64::max);
            if road - floor < UNIT.value() && highest - floor < UNIT.value() {
                continue;
            }
            let q = found.query;
            let mut centre = q.centre;
            centre[1] = Meters::new(floor);
            let most = found.sample.bearing.ultimate;
            let reached = Meters::new((found.datum - floor).max(0.0));
            let peak = found.sample.bekker.law.pressure(width, reached).value().min(most.value()).max(0.0);
            let commit = PatchCommit {
                owner: q.owner,
                sub_id: q.sub_id,
                centre,
                forward: q.forward,
                right: q.right,
                length: q.length,
                width,
                peak_pressure: Pascals::new(peak),
                plastic_sinkage: Meters::new(give),
                slip_displacement: [Meters::new(0.0); 2],
                lateral_berm_bias: 0.0,
            };
            edits.extend(remembered(ground, rut_edits(&commit), Meters::new(found.datum), width, most));
        }
        edits
            .into_iter()
            .map(|edit| {
                self.sub = self.sub.wrapping_add(1);
                Commit { body: self.id, sub: self.sub, edit }
            })
            .collect()
    }
}
