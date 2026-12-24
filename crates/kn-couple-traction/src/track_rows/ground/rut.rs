//! The rut a track's stations leave where the soil yielded under them.

use kn_math::DVec3;
use kn_physics::World;
use kn_terrain::{Commit, Edit, plane_rut_edits, remembered_each, rolled_edits, standing};
use kn_terrain_contact::{PatchCommit, SurfaceClass};
use kn_terrain_world::{UNIT, World as Ground, least};
use kn_units::{Meters, Newtons, Pascals};
use rayon::prelude::*;

use super::super::crawler::Station;
use super::press::{Found, GroundTrack};
use crate::dig::{Slipping, deeper, dug_out, standing_load};

/// How deep a crawler's tracks go before it hangs on its belly, m: its ground clearance, 0.4 to 0.5 m on excavators and
/// dozers of 20 t.
const BELLY: f64 = 0.45;

impl GroundTrack {
    /// After the step ([`Self::finish`]): the rut each station's cell that stands on its floor leaves on `ground` where
    /// the soil yielded, as the terrain's commits, and nothing where it held.
    ///
    /// The station's bottom stands past the floor of the step's road by the soil's elastic press under its load, which
    /// springs back once it has passed, and by what yielded (`super`): its cell is pressed that much under the floor,
    /// along its face, no deeper than the bedrock, and each of its ground's cells remembers the virgin pressure at the
    /// depth its floor reached under that cell's own virgin ground ([`kn_terrain::remembered_each`]), no more than the
    /// soil's bearing capacity at the depth it stands under its rut's walls.
    #[must_use]
    pub fn commits(&mut self, world: &World, ground: &Ground) -> Vec<Commit> {
        let Some(pose) = world.pose(self.track.gear.frame) else { return Vec::new() };
        self.grind(ground, world.settings().step);
        let heading = pose.rotation * self.track.gear.heading;
        // The frame's speed over the ground at the track's middle: turning, the machine carries its two tracks opposite ways.
        let count = self.track.stations.iter().map(|_| 1.0).sum::<f64>().max(1.0);
        let middle = self.track.stations.iter().map(|s| s.local).sum::<DVec3>() / count;
        let arm = pose.rotation * middle;
        let passes = world.velocity(self.track.gear.frame).map_or(0.0, |(v, w)| (v + w.cross(arm)).dot(heading));
        let tread = self.track.speed;
        let step = world.settings().step.value();
        let moves = Slipping { ground: passes, tread, step };
        // A driving belt's soil falls off its shoes as they turn up round its rear wheel, a radius out.
        let throws = moves.throws(DVec3::new(heading.x, 0.0, heading.z).normalize_or_zero()).map(|out| {
            let ends = self.track.stations.iter().map(|s| pose.transform_point(s.local).dot(out));
            (out, ends.fold(f64::NEG_INFINITY, f64::max) + 0.5 * self.track.cell + self.track.gear.radius.value())
        });
        self.bore.resize(self.track.stations.len(), 0.0);
        let leaves = |((station, found), bore): ((&Station, &Option<Found>), &mut f64)| {
            let mut edits = Vec::new();
            let load = station.state.load;
            *bore = standing_load(*bore, load, step);
            let Some(found) = found else { return edits };
            if let Some((floor, give)) = sunk(found, pose.transform_point(station.local), load) {
                edits.extend(pressed(ground, found, (floor, give)));
                let dug = digs(found, found.datum - floor, *bore, moves).min(floor - rock(found));
                if dug > 0.0 {
                    let at = (found.query.centre.map(Meters::value), floor - dug, give + dug);
                    let deeper = left(ground, found, at, found.road.normal.to_array());
                    match throws {
                        Some(way) => edits.extend(dug_out(deeper, way)),
                        None => edits.extend(deeper),
                    }
                }
            }
            edits.extend(borne(ground, found, load));
            edits
        };
        // Every station's by itself, so they are found at once.
        let stations = self
            .track
            .stations
            .par_iter()
            .with_min_len(least(self.track.stations.len(), 10))
            .zip(&self.found)
            .zip(&mut self.bore);
        let each: Vec<Vec<Edit>> = stations.map(leaves).collect();
        commits(each.into_iter().flatten().collect(), self.id, &mut self.sub)
    }
}

/// How far a patch of shoes that the ground answered `found`, `depth` under the virgin ground and bearing `load`, digs
/// itself down this step as it `moves` ([`crate::dig`]).
pub(in crate::track_rows) fn digs(found: &Found, depth: f64, load: f64, moves: Slipping) -> f64 {
    let (q, sample) = (&found.query, &found.sample);
    let pressure = Pascals::new(load.max(0.0) / (q.length.value() * q.width.value() * found.run).max(1e-9));
    let alone = sample.bekker.law.sinkage(q.width, pressure);
    deeper(depth, (alone, sample.slip_sinkage_k, BELLY), moves)
}

/// What a cell of a track that the ground answered `found` bears down with under `load`, for the faces near it, and the
/// loose soil and fill under it that it treads ([`rolled_edits`]).
pub(in crate::track_rows) fn borne(ground: &Ground, found: &Found, load: f64) -> Vec<Edit> {
    let (q, down) = (&found.query, load * found.road.normal.y);
    let mut edits = rolled_edits(ground, (q.centre, q.forward, q.right), (q.length, q.width), Newtons::new(down));
    if found.sample.surface_class != SurfaceClass::Rigid {
        edits.extend(Edit::bears(q.centre, down, q.length.value() * q.width.value()));
    }
    edits
}

/// `edits` as commits of contact `id`, numbered on from `sub`.
pub(in crate::track_rows) fn commits(edits: Vec<Edit>, id: u32, sub: &mut u32) -> Vec<Commit> {
    edits
        .into_iter()
        .map(|edit| {
            *sub = sub.wrapping_add(1);
            Commit { body: id, sub: *sub, edit }
        })
        .collect()
}

/// The bedrock's height under `found`, m.
fn rock(found: &Found) -> f64 {
    found.sample.surface_height.value() - found.sample.bedrock_clearance.value()
}

/// The floor a rigid patch of shoes stands on after the step under `load`, its `bottom` where the step left it, and how
/// far the soil gave for good to it; `None` for a patch clear of its ground or on ground that does not press.
fn sunk(found: &Found, bottom: DVec3, load: f64) -> Option<(f64, f64)> {
    let n = found.road.normal;
    // A patch clear of its floor presses nothing.
    let past = (found.road.point - bottom).dot(n);
    if found.sample.surface_class == SurfaceClass::Rigid || past < -UNIT.value() {
        return None;
    }
    // The soil springs back from its elastic press: only the rest yielded.
    let elastic = if found.stiffness > 0.0 { load.max(0.0) / found.stiffness } else { 0.0 };
    let give = (past - elastic).max(0.0) / n.y.max(1e-6);
    Some(((found.road.point.y - give).max(rock(found)), give))
}

/// The rut a rigid patch of shoes leaves on `ground` where the soil yielded under it ([`GroundTrack::commits`]): the
/// patch the ground answered `found` before the step, pressed by `give` to `floor` ([`sunk`]).
fn pressed(ground: &Ground, found: &Found, (floor, give): (f64, f64)) -> Vec<Edit> {
    // Nothing to press where the soil held and no ground under the cell stands over the floor.
    let tilt = found.road.normal.to_array();
    let highest = standing(&found.query, &found.sample, Meters::new(floor), tilt).value();
    if found.road.point.y - floor < UNIT.value() && highest < UNIT.value() {
        return Vec::new();
    }
    left(ground, found, (found.query.centre.map(Meters::value), floor, give), tilt)
}

/// The rut of a rigid patch of shoes that `found` describes, its middle at `at` over a `floor` it pressed by `give` for
/// good, lying along `tilt`: each of its ground's cells remembers the pressure it carried.
pub(in crate::track_rows) fn left(
    ground: &Ground,
    found: &Found,
    (at, floor, give): ([f64; 3], f64, f64),
    tilt: [f64; 3],
) -> Vec<Edit> {
    let q = found.query;
    let centre = [at[0], floor, at[2]].map(Meters::new);
    let most = found.sample.bearing.embedded;
    let reached = Meters::new((found.datum - floor).max(0.0) * tilt[1]);
    let peak = found.sample.bekker.law.pressure(q.width, reached).value().min(most.value()).max(0.0);
    let commit = PatchCommit {
        owner: q.owner,
        sub_id: q.sub_id,
        centre,
        forward: q.forward,
        right: q.right,
        length: q.length,
        width: q.width,
        peak_pressure: Pascals::new(peak),
        plastic_sinkage: Meters::new(give),
        slip_displacement: [Meters::new(0.0); 2],
        lateral_berm_bias: 0.0,
    };
    remembered_each(ground, plane_rut_edits(&commit, tilt), q.width, most)
}
