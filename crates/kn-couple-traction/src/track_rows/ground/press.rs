//! A track's stations asking the ground under them each step, and the footings their rows stand on.

use kn_math::DVec3;
use kn_physics::{ExternalKind, ExternalRowId, JointError, RowSide, World};
use kn_terrain::{compaction_ahead, ground_ahead, plane_height, sample, virgin};
use kn_terrain_contact::{ContactOwner, MAX_SAMPLES, PatchQuery, PatchSample, SurfaceClass};
use kn_terrain_world::{CELL, UNIT, World as Ground};
use kn_tyre::brush::Savkoor;
use kn_units::{Meters, Newtons};

use super::super::Track;
use super::super::prepare::{Footing, Yield, soil_punch};
use crate::{ASPHALT_MODULUS, ASPHALT_POISSON, RoadPoint, Soil};

/// What the ground answered one station for the coming step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Found {
    /// The sample under the station's cell.
    pub sample: PatchSample,
    /// The query it answered.
    pub query: PatchQuery,
    /// The road the station's rows met: a point on the floor it stands on, and the virgin ground's normal.
    pub road: RoadPoint,
    /// The virgin datum's height under the station.
    pub datum: f64,
    /// The station's normal stiffness on the soil's elasticity, N/m, below its yield; infinite where the soil stands
    /// rigid until it yields.
    pub stiffness: f64,
}

/// A crawler track on the terrain's ground.
#[derive(Clone, Debug, PartialEq)]
pub struct GroundTrack {
    pub(super) track: Track,
    /// Its number in the terrain's commits; its stations are its sub-contacts.
    pub(super) id: u32,
    pub(super) sub: u32,
    /// The compaction resistance's row.
    resist: ExternalRowId,
    /// Which way along its heading it runs: `1` or `-1`.
    way: f64,
    /// Each station's answer, in the stations' order.
    pub(super) found: Vec<Option<Found>>,
}

impl GroundTrack {
    /// `track` standing on the terrain's ground, numbered `id` in the terrain's commits. Its compaction resistance's
    /// row is added to `world`, holding nothing until [`Self::prepare`] finds the ground.
    ///
    /// # Errors
    ///
    /// The world's refusal of the row: the track's frame not in it.
    pub fn new(world: &mut World, track: Track, id: u32) -> Result<Self, JointError> {
        let frame = track.gear.frame;
        let at = world.pose(frame).ok_or(JointError::NoSuchBody)?.position;
        let side = RowSide::Body { body: frame, force: DVec3::X, point: at, moment: DVec3::ZERO };
        let resist = world.add_external_row(&[side], ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 })?;
        let found = vec![None; track.stations.len()];
        Ok(Self { track, id, sub: 0, resist, way: 1.0, found })
    }

    /// The track.
    #[must_use]
    pub const fn track(&self) -> &Track {
        &self.track
    }

    /// The track, to brake it.
    pub fn track_mut(&mut self) -> &mut Track {
        &mut self.track
    }

    /// Its number in the terrain's commits.
    #[must_use]
    pub const fn id(&self) -> u32 {
        self.id
    }

    /// How deep each station's floor lies under the virgin ground this step, in the stations' order.
    #[must_use]
    pub fn sinkage(&self) -> Vec<Meters> {
        self.found.iter().map(|f| Meters::new(f.map_or(0.0, |f| (f.datum - f.road.point.y).max(0.0)))).collect()
    }

    /// The compaction resistance's force along its heading over the last step.
    #[must_use]
    pub fn compaction(&self, world: &World) -> Option<Newtons> {
        world.external_row_force(self.resist).map(Newtons::new)
    }

    /// Sets the rows for the coming step from what lies under each station on `ground`. False where the frame is gone
    /// or the world refused a row.
    pub fn prepare(&mut self, world: &mut World, ground: &Ground) -> bool {
        let frame = self.track.gear.frame;
        let (Some(pose), Some((v, _))) = (world.pose(frame), world.velocity(frame)) else { return false };
        let heading = pose.rotation * self.track.gear.heading;
        let forward = DVec3::new(heading.x, 0.0, heading.z).normalize_or_zero();
        let hold = |cap: f64| ExternalKind::Bounded { cap: cap.max(0.0), slope: 0.0, rate: 0.0 };
        if forward == DVec3::ZERO {
            self.found.iter_mut().for_each(|f| *f = None);
            let none = vec![None; self.track.stations.len()];
            return world.set_external_row(self.resist, hold(0.0)) && self.track.prepare_on(world, &none);
        }
        let right = forward.cross(DVec3::Y);
        // It turns about only when the frame moves at least a 40 µm unit back the other way in a step, as a tyre on
        // the ground does: slower than that the ground cannot tell it moved.
        if v.dot(forward) * world.settings().step.value() * self.way <= -UNIT.value() {
            self.way = -self.way;
        }
        let (cell, width) = (self.track.cell, self.track.plate.width);
        let mut grounds = Vec::with_capacity(self.track.stations.len());
        let (mut drag, mut moment) = (0.0, DVec3::ZERO);
        for (k, station) in self.track.stations.iter().enumerate() {
            let point = pose.transform_point(station.local);
            let query = self.query(k, point, (forward, right));
            let found = sample(ground, &query);
            let ground_is = virgin(ground, &query, &found, width);
            let floor = ground_is.floor.value();
            let road = road_on(&found, DVec3::new(point.x, floor, point.z), ground_is.normal);
            let datum = ground_is.datum.value();
            let rock = found.surface_height.value() - found.bedrock_clearance.value();
            let area = cell * width.value();
            let stiffness = found.bearing.elastic.map_or(f64::INFINITY, |e| soil_punch(&road, e, area));
            let soil = (road.soil.is_some() && floor - rock > UNIT.value()).then(|| {
                let law = &found.bekker.law;
                // The soil yields at Bekker's pressure at the depth the station has reached, its floor's and its own
                // elastic press of it together: on the elastic soil its bottom stands under its floor.
                let sunk = (datum - point.y).max(0.0);
                let reached = if stiffness.is_finite() { sunk.max(datum - floor) } else { datum - floor };
                let z = Meters::new(reached.max(0.0));
                let p = law.pressure(width, z).value().min(found.bearing.embedded.value());
                Yield { cap: area * p.max(0.0), stroke: floor - rock, sunk, elastic: found.bearing.elastic }
            });
            if soil.is_some() && station.state.load > 0.0 {
                // The floor runs on along the ground's slope to the ground ahead. The station pays for the ground it
                // presses for good, to its floor: what its elastic press adds the soil gives back behind it.
                let under = DVec3::new(point.x, floor, point.z);
                let ahead = under + forward * (self.way * 0.5 * (cell + CELL.value()));
                let low = plane_height((under, ground_is.normal), ahead);
                let onto = ground_ahead(ground, (ahead, right), width);
                let r = compaction_ahead(ground, &found.bekker.law, &onto, width, low).value();
                drag += r;
                moment += point * r;
            }
            grounds.push(Some(Footing { road, soil }));
            if let Some(slot) = self.found.get_mut(k) {
                *slot = Some(Found { sample: found, query, road, datum, stiffness });
            }
        }
        // The drag acts where the stations that pay it stand, weighted by their shares.
        let at = if drag > 0.0 { moment / drag } else { pose.position };
        let side = [RowSide::Body { body: frame, force: forward * self.way, point: at, moment: DVec3::ZERO }];
        self.track.prepare_on(world, &grounds)
            && world.set_external_row_sides(self.resist, &side)
            && world.set_external_row(self.resist, hold(drag))
    }

    /// After the step: the track's own state read back ([`Track::finish`]).
    pub fn finish(&mut self, world: &World) {
        self.track.finish(world);
    }

    /// The query for station `k`'s cell centred under `point` along `forward`: sixteen points on a 4 × 4 grid at the
    /// centres of its quarters, across the shoes.
    fn query(&self, k: usize, point: DVec3, (forward, right): (DVec3, DVec3)) -> PatchQuery {
        let (length, width) = (self.track.cell, self.track.plate.width.value());
        let mut sample_offsets = [(Meters::new(0.0), Meters::new(0.0)); MAX_SAMPLES];
        let quarters = [-0.375, -0.125, 0.125, 0.375];
        let grid = quarters.iter().flat_map(|&f| quarters.iter().map(move |&r| (f, r)));
        for (o, (f, r)) in sample_offsets.iter_mut().zip(grid) {
            *o = (Meters::new(f * length), Meters::new(r * width));
        }
        PatchQuery {
            owner: ContactOwner(u64::from(self.id)),
            sub_id: u16::try_from(k).unwrap_or(u16::MAX),
            centre: point.to_array().map(Meters::new),
            forward: forward.to_array(),
            right: right.to_array(),
            length: Meters::new(length),
            width: Meters::new(width),
            grouser_height: self.track.plate.grouser,
            sample_offsets,
            sample_count: u8::try_from(MAX_SAMPLES).unwrap_or(u8::MAX),
        }
    }
}

/// The road a station's rows meet at `point` on its floor, along the virgin ground's `normal`: soil where the sample is
/// soil, its shear, class and weight; rock and paving at the reference road's grip and asphalt's elasticity until the
/// terrain carries a texture's grip and a rock's modulus (`terrain.md` §5.1; `docs/decisions.md` §348).
fn road_on(found: &PatchSample, point: DVec3, normal: [f64; 3]) -> RoadPoint {
    let soil = (found.surface_class != SurfaceClass::Rigid).then_some(Soil {
        shear: found.shear,
        class: found.surface_class,
        unit_weight: found.bearing.unit_weight,
    });
    RoadPoint {
        point,
        normal: DVec3::from_array(normal),
        grip: 1.0,
        sliding: Savkoor::DRY,
        young: kn_units::Pascals::new(ASPHALT_MODULUS),
        poisson: ASPHALT_POISSON,
        soil,
    }
}
