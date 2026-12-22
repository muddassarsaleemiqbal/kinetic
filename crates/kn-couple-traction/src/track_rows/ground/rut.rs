//! The rut a track's stations leave where the soil yielded under them.

use kn_math::DVec3;
use kn_physics::World;
use kn_terrain::{Commit, Edit, plane_rut_edits, remembered_each, rolled_edits, standing};
use kn_terrain_contact::{PatchCommit, SurfaceClass};
use kn_terrain_world::{UNIT, World as Ground};
use kn_units::{Meters, Newtons, Pascals};

use super::press::{Found, GroundTrack};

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
        let mut edits = Vec::new();
        for (station, found) in self.track.stations.iter().zip(&self.found) {
            if let Some(found) = found {
                edits.extend(pressed(ground, found, pose.transform_point(station.local), station.state.load));
                edits.extend(borne(ground, found, station.state.load));
            }
        }
        commits(edits, self.id, &mut self.sub)
    }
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

/// The rut a rigid patch of shoes leaves on `ground` where the soil yielded under it ([`GroundTrack::commits`]): the
/// patch the ground answered `found` before the step, its `bottom` where the step left it under `load`.
pub(in crate::track_rows) fn pressed(ground: &Ground, found: &Found, bottom: DVec3, load: f64) -> Vec<Edit> {
    if found.sample.surface_class == SurfaceClass::Rigid {
        return Vec::new();
    }
    let n = found.road.normal;
    // A patch clear of its floor presses nothing.
    let past = (found.road.point - bottom).dot(n);
    if past < -UNIT.value() {
        return Vec::new();
    }
    // The soil springs back from its elastic press: only the rest yielded.
    let elastic = if found.stiffness > 0.0 { load.max(0.0) / found.stiffness } else { 0.0 };
    let give = (past - elastic).max(0.0) / n.y.max(1e-6);
    let rock = found.sample.surface_height.value() - found.sample.bedrock_clearance.value();
    let road = found.road.point.y;
    let floor = (road - give).max(rock);
    // Nothing to press where the soil held and no ground under the cell stands over the floor.
    let tilt = found.road.normal.to_array();
    let highest = standing(&found.query, &found.sample, Meters::new(floor), tilt).value();
    if road - floor < UNIT.value() && highest < UNIT.value() {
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
