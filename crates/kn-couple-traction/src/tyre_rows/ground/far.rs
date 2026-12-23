//! A tyre far from the player on ground that gives way (`lod-systems.md` §1, the terrain row's LOD2): one look at the soil
//! under its middle in place of its patch's sixteen, and nothing pressed into the ground.
//!
//! It stands where the same laws put it (Wong, *Theory of Ground Vehicles*, 4th ed., 2008, §2.5.2): as deep as its load sinks it
//! ([`SoftTyre::sink`]), on down where the soil gives way there ([`carried`]), and as deep again as its slip digs it
//! (`crate::dig`). The rows are the tyre's own, so it shears that soil, pays its compaction and is held by its rut's walls as it is
//! near by, and goes from one to the other with its state. Its rut is only its own: how deep it stands goes with it, and it comes up out
//! of what it dug as it rolls its patch's length on to fresh ground.

use kn_math::DVec3;
use kn_physics::{ExternalKind, RowSide, World};
use kn_terrain::{crossed, pressed_depth, sample};
use kn_terrain_contact::{MAX_SAMPLES, PatchQuery, PatchSample, SurfaceClass};
use kn_terrain_soil::{Footing, capacity};
use kn_terrain_world::{CELL, CellPos, World as Ground};
use kn_tyre::brush::Savkoor;
use kn_tyre::patch::half_length;
use kn_tyre::soft::{SoftTyre, compaction};
use kn_units::{Meters, Newtons, Pascals};

use super::super::{ASPHALT_MODULUS, ASPHALT_POISSON, Plane, RoadPoint, Soil};
use super::clods::filmed;
use super::press::{Clear, Found, GroundTyre, field, height};
use super::support::{carried, soft};
use crate::dig::{Slipping, deeper, standing_load};

/// How long the ground takes to follow its load, s: longer than its carcass takes to bounce back off a step's change of depth, and
/// less than a wheel's own hop.
const SETTLES: f64 = 0.1;
/// Halvings of the depth where the soil gives way under it: to a thousandth of its radius.
const HALVINGS: u32 = 10;

impl GroundTyre {
    /// [`Self::prepare`] for a tyre far away: its rows set from one look at `ground` under its middle, which it leaves as it is
    /// ([`Self::commits`] gives nothing after it).
    pub fn prepare_far(&mut self, world: &mut World, ground: &Ground) -> bool {
        let wheel = self.tyre.wheel;
        let (Some(pose), Some((v, _))) = (world.pose(wheel), world.velocity(wheel)) else { return false };
        let centre = pose.position;
        let forward = DVec3::Y.cross(pose.rotation * self.tyre.axle);
        let forward = DVec3::new(forward.x, 0.0, forward.z).normalize_or_zero();
        let hold = |cap: f64| ExternalKind::Bounded { cap: cap.max(0.0), slope: 0.0, rate: 0.0 };
        let step = world.settings().step.value();
        let load = self.tyre.state.load;
        let bears = self.far.map_or(self.bore, |was| was + (load - was) * (step / SETTLES).min(1.0));
        self.far = Some(bears);
        if forward == DVec3::ZERO {
            (self.found, self.stood) = (None, None);
            return world.set_external_row(self.resist, hold(0.0)) && self.tyre.prepare(world, &Clear);
        }
        let right = forward.cross(DVec3::Y);
        let (size, pressure) = (self.tyre.size, Pascals::new(self.tyre.pressure));
        let deflection = size.spring.deflection(Newtons::new(self.tyre.state.spring), pressure);
        let half = half_length(size.free, deflection, size.construction).value();
        let low = centre - DVec3::Y * (size.free.value() - deflection.value());
        let mut query = self.query(low, (forward, right), (2.0 * half).max(CELL.value()));
        (query.sample_offsets, query.sample_count) = ([(Meters::new(0.0), Meters::new(0.0)); MAX_SAMPLES], 1);
        let mut found = sample(ground, &query);
        let slopes = [field(ground, low, forward), field(ground, low, right)];
        let normal = (DVec3::Y - forward * slopes[0] - right * slopes[1]).normalize_or(DVec3::Y);
        let on_soil = found.surface_class != SurfaceClass::Rigid;
        // The ground as it first lay under its middle, down to where whatever went before it pressed it.
        let cell = CellPos::under(Meters::new(centre.x), Meters::new(centre.z));
        let held = if on_soil { pressed_depth(ground, cell, size.tread).value() } else { 0.0 };
        let datum = height(ground, low, forward, right) + held;
        let slip = Slipping { ground: v.dot(forward), tread: v.dot(forward) - self.tyre.state.ahead, step };
        self.bore = standing_load(self.bore, load, step);
        let depth = if on_soil {
            let soft = soft(&size, pressure);
            let alone = self.alone(ground, (cell, datum), (&query, &found), (&soft, bears)).max(held);
            // Over its patch's length it comes to the depth of the ground it rolls on to.
            let was = self.stood.unwrap_or(held);
            let rolled = 1.0 - libm::exp(-slip.ground.abs() * step / half.max(0.5 * CELL.value()));
            let depth = (was + (alone - was) * rolled).max(alone);
            depth + deeper(depth, (Meters::new(alone), found.slip_sinkage_k, size.free.value()), slip)
        } else {
            0.0
        };
        self.stood = on_soil.then_some(depth);
        (found.side_rut_left, found.side_rut_right) = (Meters::new(depth), Meters::new(depth));
        let soil = on_soil.then_some(Soil {
            shear: found.shear,
            class: found.surface_class,
            unit_weight: found.bearing.unit_weight,
            // A leading tyre comes onto ground as high as what it presses, and one behind it onto a rut's floor. It cannot tell
            // which it is, so it takes the mean (`docs/decisions.md` §900).
            climb: Meters::new(0.5 * (depth - held).max(0.0)),
        });
        let road = RoadPoint {
            point: DVec3::new(centre.x, datum - depth, centre.z),
            normal,
            grip: if on_soil { 1.0 } else { self.on_rock(&found, filmed(ground, &query, &found), slip.ground) },
            sliding: Savkoor::DRY,
            young: Pascals::new(ASPHALT_MODULUS),
            poisson: ASPHALT_POISSON,
            soil,
            on: None,
        };
        let plane = Plane { road };
        self.found =
            Some(Found { sample: found, query, plane, datum, over: 0.0, cap: f64::INFINITY, ledge: false, lip: None });
        let work = if on_soil {
            let law = &found.bekker.law;
            let bears = law.pressure(size.tread, Meters::new(depth)).value().min(soft(&size, pressure).ground.value());
            let dents = self.lugs().map_or(0.0, |l| l.work(law, Meters::new(held), Pascals::new(bears)));
            compaction(law, size.tread, Meters::new(depth), Meters::new(held)).value() + size.tread.value() * dents
        } else {
            0.0
        };
        let resist = work + self.cover(ground, (low, right), (found.water_depth, slip.ground));
        let along = (forward - normal * normal.dot(forward)).normalize_or(forward);
        let side = [RowSide::Body { body: wheel, force: along, point: centre, moment: DVec3::ZERO }];
        // Kerbs and walls are for the tyres near by.
        let free =
            self.leans(world, 0, (forward, DVec3::ZERO), None) && self.leans(world, 1, (right, DVec3::ZERO), None);
        free && self.tyre.prepare(world, &plane)
            && self.walled(world, &found, right, depth)
            && world.set_external_row_sides(self.resist, &side)
            && world.set_external_row(self.resist, hold(if self.tyre.state.touching { resist } else { 0.0 }))
    }

    /// How deep `load` alone sinks it, m, under `datum` on `cell`.
    fn alone(
        &self,
        ground: &Ground,
        (cell, datum): (CellPos, f64),
        (query, found): (&PatchQuery, &PatchSample),
        (soft, load): (&SoftTyre, f64),
    ) -> f64 {
        let deepest = found.bedrock_clearance.value().min(self.tyre.size.free.value());
        let sunk = soft.sink(&found.bekker.law, Newtons::new(load), Meters::new(deepest)).sinkage.value();
        // The soil beside a tyre that deep is a surcharge its failure must lift, as it is in a rut it pressed (Das 2010, ch. 3).
        let (footing, shear) = (Footing::new(query.width, query.length), found.shear);
        let holds = |z: f64| {
            let beside = Meters::new(z.min(query.width.value()));
            let most = capacity(&footing, beside, shear.cohesion, shear.friction, found.bearing.unit_weight);
            carried(crossed(ground, cell, datum, datum - z), soft, most) >= load
        };
        if sunk >= deepest || holds(sunk * (1.0 + 1e-6)) {
            return sunk;
        }
        // The soil fails under it there: on down to where it holds.
        let (mut low, mut high) = (sunk, deepest);
        for _ in 0..HALVINGS {
            let middle = 0.5 * (low + high);
            if holds(middle) {
                high = middle;
            } else {
                low = middle;
            }
        }
        high
    }
}

#[cfg(test)]
mod tests;
