//! The rut a tyre leaves where the soil yielded under it (`tyres.md` §5.2 item 4).

use kn_math::DVec3;
use kn_physics::World;
use kn_terrain::{
    Commit, Edit, cell_middle, floor_units, plane_rut_edits, remembered_each, rolled_edits, standing, within_capacity,
};
use kn_terrain_contact::{PatchCommit, SurfaceClass};
use kn_terrain_world::{PRESSURE_HIGH, UNIT, World as Ground};
use kn_tyre::patch::half_length;
use kn_units::{Meters, Newtons, Pascals};

use super::ledge::Presses;
use super::press::{Found, GroundTyre};
use super::support::soft;
use crate::dig::{Slipping, deeper, dug_out, standing_load};

/// How near its cap the ground's row must carry for the soil to have yielded under it: the solve's own tolerance on a
/// capped row, a thousandth.
const YIELDED: f64 = 1e-3;
/// The most a rut's floor leans with its wheel, as a sine: 30°, a bike's in a bend; past it the wheel lies on its side.
const STEEPEST: f64 = 0.5;

impl GroundTyre {
    /// After the step ([`Self::finish`]): the rut its patch leaves on `ground` where the soil yielded, as the terrain's
    /// commits, and nothing where it held; the snow cover under it packed; what it bears down with, for the faces
    /// near it; and the loose soil and fill it rolls ([`rolled_edits`]).
    ///
    /// The tyre stands `δ` past the floor of the step's road, its geometric deflection; its carcass's spring carries
    /// the part `F` of the load the solve found that its damper does not, with `δ_c(F)` of it
    /// (`kn_tyre::gas::VerticalSpring::deflection`), so the soil gave way by
    /// the rest, `δ − δ_c`, and the patch `2a` at `δ_c` is pressed that much under the floor, no deeper than the
    /// bedrock. Each cell remembers the virgin pressure at the depth its floor reached under its own virgin datum, its
    /// bank plus the depth its memory already holds ([`kn_terrain::remembered_each`], as a track's station's,
    /// `docs/decisions.md` §374), past the soil's bearing capacity too: the memory is the record of how deep the ground
    /// was pressed, from which its virgin datum is read back, and what the soil carries is held to its capacity where
    /// it is read ([`super::support::carried`]). Held to the capacity, a cell pressed past it read its virgin datum
    /// back at the bank plus the capacity's depth, so the datum followed the tyre down, its sinkage stayed at that
    /// depth, and a light truck's tyre whose load needed more sank on through dry sand and silt (C1, §484). A press the
    /// soil did not yield to is held to that depth first ([`kn_terrain::within_capacity`]) and remembered as held:
    /// remembered first, a press held short remembered the depth it was not pressed to, and the next step read the
    /// ground 4 cm higher than it was. A plane through the patch is not consulted: fitted through the tyre's own rut
    /// and the fresh ground ahead, it carried a cell's rounding into the next press, tilted forward, and the tyre crept
    /// deeper as it rolled.
    #[must_use]
    pub fn commits(&mut self, world: &World, ground: &Ground) -> Vec<Commit> {
        if self.far.is_some() {
            return Vec::new();
        }
        let mut edits =
            match self.found.as_ref().filter(|_| self.tyre.state.touching).map(|f| (f.query, f.sample.snow_glaze)) {
                Some((query, glazed)) => {
                    self.polish += super::snow::polished(&self.tyre.state, &query, world.settings().step);
                    let glaze = super::snow::due(&mut self.polish, glazed);
                    super::snow::pack(ground, &query, glaze)
                }
                _ => Vec::new(),
            };
        edits.extend(self.rut(world, ground));
        if let Some(found) = self.found.as_ref() {
            let q = &found.query;
            let down = if self.tyre.state.touching { self.tyre.state.load * found.plane.road.normal.y } else { 0.0 };
            edits.extend(rolled_edits(ground, (q.centre, q.forward, q.right), (q.length, q.width), Newtons::new(down)));
            if found.sample.surface_class != SurfaceClass::Rigid {
                edits.extend(Edit::bears(q.centre, down, q.length.value() * q.width.value()));
            }
        }
        edits
            .into_iter()
            .map(|edit| {
                self.sub = self.sub.wrapping_add(1);
                Commit { body: self.id, sub: self.sub, edit }
            })
            .collect()
    }

    /// How far its tread's slip lowers the floor under it this step, `depth` under the ground as it first lay (`crate::dig`).
    fn digs(&self, world: &World, found: &Found, depth: f64) -> f64 {
        let size = self.tyre.size;
        let soft = soft(&size, Pascals::new(self.tyre.pressure));
        let law = found.sample.bekker.law;
        let alone = soft.sink(&law, Newtons::new(self.bore), found.sample.bedrock_clearance).sinkage;
        deeper(depth, (alone, found.sample.slip_sinkage_k, size.free.value()), self.slipping(world, found))
    }

    /// How its tread moves over the ground: the ground's speed past it is its rolling and its slip ahead together.
    fn slipping(&self, world: &World, found: &Found) -> Slipping {
        let forward = DVec3::from_array(found.query.forward);
        let ground = world.velocity(self.tyre.wheel).map_or(0.0, |(v, _)| v.dot(forward));
        Slipping { ground, tread: ground - self.tyre.state.ahead, step: world.settings().step.value() }
    }

    /// The rut's own edits ([`Self::commits`]).
    fn rut(&mut self, world: &World, ground: &Ground) -> Vec<Edit> {
        self.bore = standing_load(self.bore, self.tyre.state.load, world.settings().step.value());
        let Some(found) = self
            .found
            .filter(|f| f.sample.surface_class != SurfaceClass::Rigid && self.tyre.state.touching)
            .filter(|f| !f.ledge || f.lip.is_some())
        else {
            // Clear of the soil it climbs from nothing: it comes down on the ground as it finds it.
            self.stood = None;
            return Vec::new();
        };
        if let Some((beside, presses)) = found.lip {
            return self.pressed_beside(ground, &Found { plane: beside, ..found }, presses);
        }
        let Some(contact) = self.tyre.contact(world, &found.plane) else { return Vec::new() };
        let size = self.tyre.size;
        let carcass = size.spring.deflection(Newtons::new(self.tyre.state.spring), Pascals::new(self.tyre.pressure));
        let n = contact.frame[0];
        // The soil's give along the road's normal, as a drop of the floor.
        let yielded = self.tyre.state.load >= found.cap * (1.0 - YIELDED);
        let give = if yielded { (contact.deflection - carcass.value()).max(0.0) / n.y.max(1e-6) } else { 0.0 };
        let rock = found.sample.surface_height.value() - found.sample.bedrock_clearance.value();
        let road = found.plane.road.point.y;
        let length = (2.0 * half_length(size.free, carcass, size.construction).value()).max(found.query.length.value());
        let floor = (road - give).max(rock);
        let dug = self.digs(world, &found, found.datum - found.over - floor).min(floor - rock);
        self.stood = self.stood.map(|_| found.datum - floor + dug);
        // Nothing to press where the soil held and no ground under the patch stands over the floor.
        let floors = self.leaned(&found, (contact.camber, contact.frame), (floor, carcass.value(), length));
        let tilt = floors.to_array();
        let highest = standing(&found.query, &found.sample, Meters::new(floor), tilt).value();
        let mut edits = Vec::new();
        if road - floor >= UNIT.value() || highest >= UNIT.value() {
            edits = self.left((Some(world), ground), (&found, floors), (floor, give, length), yielded);
        }
        if dug > 0.0 {
            let deeper = self.left((Some(world), ground), (&found, floors), (floor - dug, give + dug, length), true);
            if let Some(out) = self.slipping(world, &found).throws(DVec3::from_array(found.query.forward)) {
                // The soil comes off the tread as it rises behind the wheel, the wheel's radius out.
                let end = DVec3::from_array(found.query.centre.map(Meters::value)).dot(out) + size.free.value();
                edits.extend(dug_out(deeper, (out, end)));
            } else {
                edits.extend(deeper);
            }
        }
        edits
    }

    /// The rut it goes on leaving in the softer soil beside a packed lip it climbs: down to the floor it stood on there, as far as its ground
    /// pressure presses that soil, for the lip bears the rest of its load, and nothing of the lip itself, too hard for how it `presses`. Pressed to
    /// that floor however deep, a tractor's rear tyre that had come through the hole its front one stood in left a trench beside the front
    /// one's rut from there on, and rode on the rut's edge for good (decisions §1057). That pressure is what bounds it, and not the wheel's round
    /// ([`Self::under_it`]): the wheel already rides up on the lip, and what it left beside it at the height of its round it fell onto.
    fn pressed_beside(&mut self, ground: &Ground, found: &Found, presses: Presses) -> Vec<Edit> {
        self.stood = None;
        let road = found.plane.road;
        let mut edits =
            self.left((None, ground), (found, road.normal), (road.point.y, 0.0, found.query.length.value()), false);
        edits.retain(
            |edit| !matches!(edit, Edit::Press { cell, .. } if presses.lip(ground, &ground.spot(*cell), road.point.y).is_some()),
        );
        for edit in &mut edits {
            if let Edit::Press { cell, floor, .. } = edit {
                *floor = (*floor).max(floor_units(presses.stands(ground, *cell)));
            }
        }
        edits
    }

    /// The normal of the floor it presses at the height `floor` over `length`, leaning as the wheel does as far as the soil lets
    /// it: a tread that leans presses deeper to that side, and its carcass, squeezed by `carcass`, and the soil under it turn
    /// against each other as two springs in a line, each as stiff across the tread as it is up and down.
    fn leaned(&self, found: &Found, (camber, [n, _, across]): (f64, [DVec3; 3]), at: (f64, f64, f64)) -> DVec3 {
        let (floor, carcass, length) = at;
        let (law, width) = (found.sample.bekker.law, self.tyre.size.tread);
        let deep = ((found.datum - floor) * n.y).max(UNIT.value());
        let presses = |z: f64| law.pressure(width, Meters::new(z)).value();
        // By Bekker's own slope there, over a hundredth of the depth.
        let soil = (presses(deep * 1.01) - presses(deep)) / (0.01 * deep) * length * width.value();
        let tyre = self.tyre.state.load / carcass.max(UNIT.value());
        let share = tyre / (tyre + soil);
        if !share.is_finite() {
            return n;
        }
        (n + across * (camber.clamp(-STEEPEST, STEEPEST) * share)).normalize()
    }

    /// A rut's `edits` with no cell pressed lower than the wheel's own round reaches over it. The patch's plane is the ground's own slope there:
    /// beside a pit it may stand on end, and pressed as it stood it put cells a metre and more under the tyre (decisions §1053).
    pub(super) fn under_it(&self, world: &World, forward: [f64; 3], mut edits: Vec<Edit>) -> Vec<Edit> {
        let Some(pose) = world.pose(self.tyre.wheel) else { return edits };
        let (ahead, axle, size) = (DVec3::from_array(forward), pose.rotation * self.tyre.axle, self.tyre.size);
        let round = size.free.value();
        // Its shoulder, where it leans.
        let hub = pose.position.y - 0.5 * size.width.value() * axle.y.abs();
        for edit in &mut edits {
            if let Edit::Press { cell, floor, .. } = edit {
                let off = (cell_middle(*cell) - pose.position).dot(ahead);
                let low = hub - libm::sqrt((round * round - off * off).max(0.0));
                *floor = (*floor).max(floor_units(low));
            }
        }
        edits
    }

    /// The rut under its patch, `length` long, on a `floor` it pressed by `give` for good: no deeper than the soil's
    /// bearing capacity reaches unless it `yielded` or was dug, and with its `world` no lower than the wheel's round there.
    fn left(
        &self,
        (world, ground): (Option<&World>, &Ground),
        (found, floors): (&Found, DVec3),
        (floor, give, length): (f64, f64, f64),
        yielded: bool,
    ) -> Vec<Edit> {
        let (q, n) = (found.query, found.plane.road.normal);
        let mut centre = q.centre;
        centre[1] = Meters::new(floor);
        let width = self.tyre.size.tread;
        let most = found.sample.bearing.embedded;
        let reached = Meters::new((found.datum - floor).max(0.0) * n.y);
        let peak = found.sample.bekker.law.pressure(width, reached).value().min(most.value()).max(0.0);
        let commit = PatchCommit {
            owner: q.owner,
            sub_id: q.sub_id,
            centre,
            forward: q.forward,
            right: q.right,
            length: Meters::new(length),
            width,
            peak_pressure: Pascals::new(peak),
            plastic_sinkage: Meters::new(give),
            slip_displacement: [Meters::new(0.0); 2],
            lateral_berm_bias: 0.0,
        };
        let mut edits = plane_rut_edits(&commit, floors.to_array());
        if let Some(world) = world {
            edits = self.under_it(world, q.forward, edits);
        }
        let edits = if yielded { edits } else { within_capacity(ground, edits, width, most) };
        remembered_each(ground, edits, width, PRESSURE_HIGH)
    }
}
