//! A track's stations asking the ground under them each step, and the footings their rows stand on.

use kn_math::DVec3;
use kn_physics::{ExternalKind, ExternalRowId, JointError, Pose, RowSide, World};
use kn_terrain::{
    GroundPoint, Springing, Virgin, cell_middle, compaction_ahead, compaction_springing, ground_ahead, ground_points,
    plane_height, sample, soil_left, virgin_of, virgin_pressure,
};
use kn_terrain_contact::{ContactOwner, MAX_SAMPLES, PatchQuery, PatchSample, SurfaceClass};
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{CELL, CellPos, UNIT, World as Ground, least};
use kn_track::shoe::{Grousers, Plate};
use kn_tyre::brush::Savkoor;
use kn_units::{Meters, Newtons};
use rayon::prelude::*;

use super::super::Track;
use super::super::crawler::Station;
use super::super::prepare::{Footing, Yield, flat_punch, soil_punch};
use super::rest::{bear, covered, resting};
use crate::decks::{Laid, Tread};
use crate::{ASPHALT_MODULUS, ASPHALT_POISSON, RoadPoint, Soil};

/// The least upright part of the normal of a face that lies on the ground's columns as a plate: 45° off level. Laid
/// along a steeper face, a rut falls more than a cell's width from one cell to the next, faster than a height field
/// can hold it, and its cells run down to the bedrock. A track standing steeper than that, on its nose or on its
/// side, stands on its edge, and the ground pushes an edge back along the ground's own normal (Johnson, *Contact
/// Mechanics*, 1985, §1.1: where one surface has no tangent plane, the other's gives the contact's).
const STEEP: f64 = core::f64::consts::FRAC_1_SQRT_2;

/// The cosine of the angle a track's face and the hill it lies on stay within, 10°: its stations' sinkages differ by no
/// more than about a tenth of a metre a metre.
const APART: f64 = 0.985;

/// What the ground answered one station for the coming step.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(in crate::track_rows) struct Found {
    /// The sample under the station's cell.
    pub sample: PatchSample,
    /// The query it answered.
    pub query: PatchQuery,
    /// The road the station's rows met: a point on the floor its shoes' face rests on, and the face's normal.
    pub road: RoadPoint,
    /// The virgin datum's height under the station.
    pub datum: f64,
    /// How deep under the virgin ground the station leaves its rut as the step starts: the deepest its face stands
    /// under the ground it presses less the elastic press of its last load, which the soil gives back behind it.
    pub rut: f64,
    /// The station's normal stiffness on the soil's elasticity, N/m, below its yield; infinite where the soil stands
    /// rigid until it yields.
    pub stiffness: f64,
    /// The share of its cell that bears on the soil under a roller ([`Borne`]).
    pub run: f64,
}

/// What one station's look at the ground found: what its rows stand on, its answer, and what it pays to press its rut, at which place and
/// which way.
type Look = (Footing, Option<Found>, Option<(f64, DVec3, DVec3)>);

/// A crawler track on the terrain's ground.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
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
    /// The load each station has stood under over the last second or so, N (`crate::dig`).
    #[serde(default)]
    pub(super) bore: Vec<f64>,
    /// Its shoes' bars, where they wear, and how high they stood when new (`super::shoes`).
    #[serde(default)]
    pub(super) bars: Option<(Grousers, Meters)>,
    /// What [`Self::foresee_over`] found for the coming step, by station.
    #[serde(skip)]
    foreseen: Option<Vec<Look>>,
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
        Ok(Self { track, id, sub: 0, resist, way: 1.0, found, bore: Vec::new(), bars: None, foreseen: None })
    }

    /// Takes the track's rows out of `world`, its last step in it.
    pub fn remove(&self, world: &mut World) {
        for row in self.track.stations.iter().flat_map(|s| s.rows).chain([self.track.hub, self.resist]) {
            world.remove_external_row(row);
        }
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

    /// How deep each station leaves its rut under the virgin ground this step, in the stations' order.
    #[must_use]
    pub fn sinkage(&self) -> Vec<Meters> {
        self.found.iter().map(|f| Meters::new(f.map_or(0.0, |f| f.rut.max(0.0)))).collect()
    }

    /// The compaction resistance's force along its heading over the last step.
    #[must_use]
    pub fn compaction(&self, world: &World) -> Option<Newtons> {
        world.external_row_force(self.resist).map(|f| Newtons::new(f * self.way))
    }

    /// The soil under its middle and how full of water its pores are, for its chain ([`super::super::Guides::stand_in`]).
    #[must_use]
    pub fn soil(&self, ground: &Ground) -> Option<(SoilKind, f64)> {
        let found = self.found.get(self.found.len() / 2)?.as_ref()?;
        let [x, _, z] = found.query.centre;
        let cell = CellPos::under(x, z);
        Some((ground.kind_at(cell, ground.solid_units(cell))?, f64::from(ground.moisture(cell)) / 255.0))
    }

    /// Sets the rows for the coming step from what lies under each station on `ground`. False where the frame is gone
    /// or the world refused a row.
    pub fn prepare(&mut self, world: &mut World, ground: &Ground) -> bool {
        self.prepare_over(world, ground, &Laid::default())
    }

    /// [`Self::prepare`] with decks over the ground (`crate::Decks`): a station over one that lies higher than the ground
    /// under it stands on the deck and leaves the ground alone.
    pub fn prepare_over(&mut self, world: &mut World, ground: &Ground, decks: &Laid) -> bool {
        let frame = self.track.gear.frame;
        let Some(pose) = world.pose(frame) else { return false };
        let forward = self.forward(&pose);
        let hold = |cap: f64| ExternalKind::Bounded { cap: cap.max(0.0), slope: 0.0, rate: 0.0 };
        let Some(looks) = self.foreseen.take().or_else(|| self.look(world, ground, decks)) else {
            self.found.iter_mut().for_each(|f| *f = None);
            let none = vec![None; self.track.stations.len()];
            return world.set_external_row(self.resist, hold(0.0)) && self.track.prepare_on(world, &none);
        };
        let mut grounds = Vec::with_capacity(looks.len());
        let (mut drag, mut moment, mut along) = (0.0, DVec3::ZERO, DVec3::ZERO);
        let slots = self.found.iter_mut().map(Some).chain(core::iter::repeat_with(|| None));
        for ((footing, found, pays), slot) in looks.into_iter().zip(slots) {
            if let Some((r, point, way)) = pays {
                drag += r;
                moment += point * r;
                along += way * r;
            }
            grounds.push(Some(footing));
            if let Some(slot) = slot {
                *slot = found;
            }
        }
        // The drag acts along the ground where the stations that pay it stand, weighted by their shares.
        let at = if drag > 0.0 { moment / drag } else { pose.position };
        let side = [RowSide::Body {
            body: frame,
            force: along.normalize_or(forward) * self.way,
            point: at,
            moment: DVec3::ZERO,
        }];
        self.track.prepare_on(world, &grounds)
            && world.set_external_row_sides(self.resist, &side)
            && world.set_external_row(self.resist, hold(drag))
    }

    /// Works out what [`Self::prepare_over`] `decks` sets for the coming step without touching the world, so many tracks can look at the
    /// ground at once. The next `prepare_over` sets it as it was found: neither the frame nor the ground may move between the two.
    pub fn foresee_over(&mut self, world: &World, ground: &Ground, decks: &Laid) {
        self.foreseen = self.look(world, ground, decks);
    }

    /// The way it lies over the ground, level; nothing where it stands on end.
    fn forward(&self, pose: &Pose) -> DVec3 {
        let heading = pose.rotation * self.track.gear.heading;
        DVec3::new(heading.x, 0.0, heading.z).normalize_or_zero()
    }

    /// Every station's look at the ground for the coming step; none where the frame is gone or stands on end.
    fn look(&mut self, world: &World, ground: &Ground, decks: &Laid) -> Option<Vec<Look>> {
        let frame = self.track.gear.frame;
        let (pose, (v, _)) = world.pose(frame).zip(world.velocity(frame))?;
        let heading = pose.rotation * self.track.gear.heading;
        let forward = self.forward(&pose);
        if forward == DVec3::ZERO {
            return None;
        }
        let right = forward.cross(DVec3::Y);
        // It turns about only when the frame moves at least a 40 µm unit back the other way in a step, as a tyre on
        // the ground does: slower than that the ground cannot tell it moved.
        if v.dot(forward) * world.settings().step.value() * self.way <= -UNIT.value() {
            self.way = -self.way;
        }
        let (cell, width) = (self.track.cell, self.track.plate.width);
        let face = self.face(world, heading);
        let flat = face.filter(|f| f.y >= STEEP);
        // A track past [`STEEP`] stands on its shoes' ends: only their share seen from above is over ground.
        let over = if flat.is_none() { face.map_or(1.0, |f| f.y) } else { 1.0 };
        let borne = self.track.links.map(|tension| Borne { pitch: self.track.plate.pitch.value(), tension });
        let (id, way, plate) = (self.id, self.way, &self.track.plate);
        // Every station looks at the ground by itself, so they do so at once.
        let look = |(k, station): (usize, &Station)| {
            let point = pose.transform_point(station.local);
            if let Some(road) = decks.above(ground, point, Tread::Steel) {
                return (Footing { road, soil: None }, None, None);
            }
            let query = shoe_query((id, k), (cell, plate), point, (forward, right));
            let Probed { found, footing, ground_is, pressed, .. } =
                probe(ground, &query, (point, flat), (station.state.load, (over, borne)));
            let stiffness = found.stiffness;
            let pays = (footing.soil.is_some() && station.state.load > 0.0).then(|| {
                // The rut's floor, the lowest ground under the virgin plane, runs on along the ground's slope to the
                // ground ahead. The station pays for the ground it presses for good, to that floor, by the work it took
                // to press it there and the soil's coming back; what it presses its leader's rut in it is given back.
                let under = DVec3::new(point.x, ground_is.floor.value(), point.z);
                let ahead = under + forward * (way * 0.5 * (cell + CELL.value()));
                let low = |cell, _| plane_height((under, lies(flat, ground_is.normal)), cell_middle(cell));
                let onto = ground_ahead(ground, (ahead, right), width);
                let r = if stiffness.is_finite() {
                    let give = pressed / stiffness;
                    let soil = Springing { give, most: found.sample.bearing.embedded };
                    compaction_springing(ground, &onto, (width, low), soil).value()
                } else {
                    compaction_ahead(ground, &onto, width, low).value()
                };
                let n = found.road.normal;
                (r, point, (forward - n * n.dot(forward)).normalize_or(forward))
            });
            (footing, Some(found), pays)
        };
        let stations = self.track.stations.par_iter().with_min_len(least(self.track.stations.len(), 25));
        Some(stations.enumerate().map(look).collect())
    }

    /// After the step: the track's own state read back ([`Track::finish`]).
    pub fn finish(&mut self, world: &World) {
        self.track.finish(world);
    }

    /// The shoes' face, world: square to the track's `heading` (world) and its sprocket's axle, rising. None where the
    /// sprocket is gone.
    fn face(&self, world: &World, heading: DVec3) -> Option<DVec3> {
        let axle = world.pose(self.track.gear.sprocket)?.rotation * self.track.gear.axle;
        let face = heading.cross(axle).try_normalize()?;
        Some(if face.y < 0.0 { -face } else { face })
    }
}

/// The query of a patch `length` long of the shoes `plate` centred under `point` along `forward`, sub-contact `k` of
/// contact `id`: sixteen points on a 4 × 4 grid at the centres of its quarters, across the shoes.
pub(in crate::track_rows) fn shoe_query(
    (id, k): (u32, usize),
    (length, plate): (f64, &Plate),
    point: DVec3,
    (forward, right): (DVec3, DVec3),
) -> PatchQuery {
    let width = plate.width.value();
    let mut sample_offsets = [(Meters::new(0.0), Meters::new(0.0)); MAX_SAMPLES];
    let quarters = [-0.375, -0.125, 0.125, 0.375];
    let grid = quarters.iter().flat_map(|&f| quarters.iter().map(move |&r| (f, r)));
    for (o, (f, r)) in sample_offsets.iter_mut().zip(grid) {
        *o = (Meters::new(f * length), Meters::new(r * width));
    }
    PatchQuery {
        owner: ContactOwner(u64::from(id)),
        sub_id: u16::try_from(k).unwrap_or(u16::MAX),
        centre: point.to_array().map(Meters::new),
        forward: forward.to_array(),
        right: right.to_array(),
        length: Meters::new(length),
        width: Meters::new(width),
        grouser_height: plate.grouser,
        sample_offsets,
        sample_count: u8::try_from(MAX_SAMPLES).unwrap_or(u8::MAX),
    }
}

/// The part of a station's cell that bears on the soil under a roller of a track on links ([`Track::on_links`]).
#[derive(Clone, Copy, Debug)]
pub(in crate::track_rows) struct Borne {
    /// The links' pitch, m.
    pitch: f64,
    /// The ground run's tension, N.
    tension: f64,
}

impl Borne {
    /// The share of the cell of `query` that bears where the ground answered `found`. The shoe under the roller stands
    /// flat, a pitch long. The roller ahead has pressed the soil beside it as flat, so the belt leaves the shoe on soil
    /// that only springs back: a cable of tension `T` on a bed of `k` pascals a metre and `b` wide, `T z'' = b k z`,
    /// which bears on `√(T / b k)` of it each side, `k` the
    /// shoe's own punch over its area.
    fn share(&self, found: &PatchSample, query: &PatchQuery) -> f64 {
        let (cell, width) = (query.length.value(), query.width.value());
        let beside = found.bearing.elastic.map_or(0.0, |e| {
            let area = self.pitch * width;
            let bed = flat_punch(e, area) / area;
            2.0 * libm::sqrt(self.tension / (width * bed))
        });
        let share = (self.pitch + if beside.is_finite() { beside } else { 0.0 }) / cell;
        if share.is_finite() { share.clamp(0.0, 1.0) } else { 1.0 }
    }
}

/// What the ground answers a rigid patch of shoes: what it found, the footing its rows stand on and the virgin ground.
pub(in crate::track_rows) struct Probed {
    pub found: Found,
    pub footing: Footing,
    pub ground_is: Virgin,
    pub points: Vec<GroundPoint>,
    /// The area of the shoes' face that presses the ground, m².
    pub pressed: f64,
}

/// Asks `ground` what lies under the shoes of `query`'s patch, their bottom through `point` square to their `face`
/// (the ground's own normal where there is none), which last carried `load`, `over` of the patch over
/// ground as seen from above and, on links, `borne` on it.
pub(in crate::track_rows) fn probe(
    ground: &Ground,
    query: &PatchQuery,
    (point, face): (DVec3, Option<DVec3>),
    (load, (over, borne)): (f64, (f64, Option<Borne>)),
) -> Probed {
    let width = query.width;
    let mut found = sample(ground, query);
    let run = borne.map_or(1.0, |b| b.share(&found, query));
    let area = query.length.value() * width.value() * over * run;
    let points = ground_points(ground, query, &found, width);
    let ground_is = virgin_of(&points, query, &found);
    let ground_is = Virgin { normal: eased(DVec3::from_array(ground_is.normal)).to_array(), ..ground_is };
    let n = face.unwrap_or_else(|| DVec3::from_array(ground_is.normal));
    // Soil that stands rigid until it yields holds the face at the ground it presses: at the higher ground its front has
    // only begun to come under, the ground it already stands in would carry nothing.
    let half = [0.5 * query.length.value(), 0.5 * width.value()];
    let ways = (DVec3::from_array(query.forward), DVec3::from_array(query.right));
    let under = found.bearing.elastic.is_none().then(|| covered(&points, ways, half));
    let highest = resting(under.as_deref().unwrap_or(&points), (point, n)).unwrap_or(ground_is.floor.value() - point.y);
    let floor = point.y + highest / n.y.max(1e-6);
    // Over a shaft down to the rock the face still stands on the soil beside it.
    if let Some(clear) = beside_rock(ground, &points, (point, n), &found) {
        (found.surface_class, found.bedrock_clearance) = (SurfaceClass::Deformable, clear);
    }
    let road = road_on(&found, DVec3::new(point.x, floor, point.z), n.to_array());
    let rock = found.surface_height.value() - found.bedrock_clearance.value();
    let bearing = (road.soil.is_some() && floor - rock > UNIT.value()).then(|| {
        let give = found.bearing.elastic.map(|e| area / soil_punch(&road, e, area));
        let most = found.bearing.embedded.value();
        bear(&points, (point, n, highest), give, |cell, datum, low| {
            virgin_pressure(ground, cell, (datum, low), width).value().min(most)
        })
    });
    let share = bearing.map_or(1.0, |b| b.share);
    // The virgin ground over the shoes: as deep over their face as the ground it presses stands, on the mean.
    let datum = bearing.map_or(ground_is.datum.value(), |b| point.y + b.depth);
    let stiffness = found.bearing.elastic.map_or(f64::INFINITY, |e| soil_punch(&road, e, area * share));
    let soil = bearing.map(|b| Yield {
        cap: area * b.pressure,
        stroke: (floor - rock) * n.y,
        sunk: b.sunk * n.y,
        elastic: found.bearing.elastic,
    });
    // Their elastic press, along their face's normal, straight down.
    let back = if stiffness.is_finite() { load.max(0.0) / (stiffness * n.y.max(1e-6)) } else { 0.0 };
    let rut = bearing.map_or(datum - (point.y + back).min(floor), |b| b.sunk - back).max(0.0);
    let found = Found { sample: found, query: *query, road, datum, rut, stiffness, run };
    Probed { found, footing: Footing { road, soil }, ground_is, points, pressed: area * share }
}

/// The normal of the plane a station's floor runs on along to the ground ahead: the ground's own, `normal`, on a hill,
/// which a `flat` track lies along; the track's face's where the two part by more than [`APART`]. Then the ground's is no
/// hill but the edge of a cut inside the patch, and its plane, run on, would have the station press the ground ahead of
/// it 0.3 m deep: a dozer that had dug to its blade's edge could not back out against 17 t of it.
fn lies(flat: Option<DVec3>, normal: [f64; 3]) -> [f64; 3] {
    flat.filter(|f| f.dot(DVec3::from_array(normal)) < APART).map_or(normal, |f| f.to_array())
}

/// The unit normal `n` of the ground under an edge, stood up to [`STEEP`] where the ground is steeper: the wall of a cut
/// is a step between two of the ground's columns, and a rut laid along it runs down to the bedrock as one along a face
/// that steep does.
fn eased(n: DVec3) -> DVec3 {
    let level = DVec3::new(n.x, 0.0, n.z).normalize_or_zero();
    if n.y >= STEEP { n } else { (DVec3::Y + level) * STEEP }
}

/// The soil under the mean height of the ground `found` tells of rock at its middle, m, where the point of `points`
/// that the face through `point` square to `n` rests on stands on soil instead: `None` where it stands on rock too.
fn beside_rock(ground: &Ground, points: &[GroundPoint], at: (DVec3, DVec3), found: &PatchSample) -> Option<Meters> {
    if found.surface_class != SurfaceClass::Rigid {
        return None;
    }
    let most = resting(points, at)?;
    let on = points.iter().find(|g| resting(core::slice::from_ref(g), at).is_some_and(|h| h >= most))?;
    let soil = soil_left(ground, on.cell);
    let rock = on.surface.value() - soil.value();
    (soil > UNIT).then(|| Meters::new((found.surface_height.value() - rock).max(0.0)))
}

/// The road a station's rows meet at `point` on its floor, along the virgin ground's `normal`: soil where the sample is
/// soil, its shear, class and weight; rock and paving at the reference road's grip and asphalt's elasticity until the
/// terrain carries a texture's grip and a rock's modulus (`terrain.md` §5.1; `docs/decisions.md` §348).
fn road_on(found: &PatchSample, point: DVec3, normal: [f64; 3]) -> RoadPoint {
    let soil = (found.surface_class != SurfaceClass::Rigid).then_some(Soil {
        shear: found.shear,
        class: found.surface_class,
        unit_weight: found.bearing.unit_weight,
        climb: Meters::new(0.0),
    });
    RoadPoint {
        point,
        normal: DVec3::from_array(normal),
        grip: 1.0,
        sliding: Savkoor::DRY,
        young: kn_units::Pascals::new(ASPHALT_MODULUS),
        poisson: ASPHALT_POISSON,
        soil,
        on: None,
    }
}
