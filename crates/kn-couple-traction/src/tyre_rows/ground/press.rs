//! A tyre standing on the ground each step: its patch's question to the ground, the road its rows meet and the soil's
//! support under them.

use kn_math::DVec3;
use kn_physics::{BodyId, Burden, ExternalKind, ExternalRowId, JointError, JointId, Notebook, Notes, RowSide, World};
use kn_terrain::{
    Ahead, Column, Commit, GroundPoint, Virgin, cell_middle, compaction_ahead, crossed, ground_ahead, ground_points,
    plane_height, sample, virgin_of,
};
use kn_terrain_contact::{ContactOwner, MAX_SAMPLES, PatchQuery, PatchSample, SurfaceClass};
use kn_terrain_world::{CELL, CellPos, GRAVITY, UNIT, World as Ground, least};
use kn_tyre::brush::Savkoor;
use kn_tyre::gas::Edge;
use kn_tyre::patch::half_length;
use kn_tyre::road::{mud_grip, road_grip};
use kn_tyre::season::Shod;
use kn_tyre::size::Generated;
use kn_tyre::soft::Lugs;
use kn_tyre::thermal::Tread;
use kn_tyre::wet::{drag, drainage, grip, hydroplaning_speed};
use kn_units::{Meters, MetersPerSecond, Newtons, Pascals};
use rayon::prelude::*;

use super::super::wheel::IDLE_NORMAL;
use super::super::{ASPHALT_MODULUS, ASPHALT_POISSON, Around, Life, Plane, Road, RoadPoint, Soil, Tyre};
use super::climb::climbed;
use super::clods::filmed;
use super::lanes::rested;
use super::ledge::{Felt, Presses, Wheel, felt};
use super::support::{carried, finished, soft};
use crate::decks::{Laid, Tread as Shoe};

/// The tread of a tyre with no life of its own: a car tyre's 8 mm, new (`kn_tyre::wet`).
const NEW_TREAD: Tread = Tread::new(Meters::new(0.008), 1.0);

/// The damping of a tyre squeezed on a wall, over critical for the mass its push would carry: an estimate, for its rubber's
/// own loss and its tread's rubbing on the wall.
const WALL_DAMPING: f64 = 0.1;
/// How far a tyre's sidewall bulges past its rim, over its width: an estimate.
const BULGE: f64 = 0.1;

/// Water deeper than this stands on the road rather than in its texture, m (`tyres.md` §4.2: grooves drain freely below
/// it).
const STANDING: f64 = 0.5e-3;

/// What the ground answered a tyre for the coming step.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) struct Found {
    /// The sample under the patch.
    pub sample: PatchSample,
    /// The query it answered.
    pub query: PatchQuery,
    /// The road the tyre's rows met: the plane through the floor it stands on, along the virgin ground's normal.
    pub plane: Plane,
    /// The virgin datum's height under the patch's centre.
    pub datum: f64,
    /// How far over the ground as it first lay that datum stands ([`kn_terrain::GroundPoint::lay`]): soil that falls back
    /// into a rut and is trodden in lifts its floor, and the memory of its pressure with it.
    #[serde(default)]
    pub over: f64,
    /// The load the soil carried, newtons (infinite where it holds whatever it is given).
    pub cap: f64,
    /// Whether it rides on a ledge of hard ground, whatever lies under its middle (`super::ledge`).
    #[serde(default)]
    pub ledge: bool,
    /// Where that ledge is packed soil's lip alone, the plane its patch presses the softer soil beside it to, and how
    /// hard it presses.
    #[serde(default)]
    pub lip: Option<(Plane, Presses)>,
}

/// A pneumatic tyre on a wheel, standing on the terrain's ground.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct GroundTyre {
    pub(super) tyre: Tyre,
    /// Its number in the terrain's commits.
    pub(super) id: u32,
    pub(super) sub: u32,
    /// The compaction resistance's row.
    pub(super) resist: ExternalRowId,
    /// Which way along its heading it rolls: `1` or `-1`.
    way: f64,
    pub(super) found: Option<Found>,
    /// How deep under the virgin ground it stood after the last step, where it stood on soil: what it climbs from.
    pub(super) stood: Option<f64>,
    /// The load it has stood under over the last second or so, N (`crate::dig`).
    #[serde(default)]
    pub(super) bore: f64,
    /// How far it has polished the snow since it last laid any of that on the ground, as an exponent (`super::snow`).
    #[serde(default)]
    pub(super) polish: f64,
    /// The rows of a wall it is driven into and of a kerb against its side (`super::ledge`), once it has met one.
    #[serde(default)]
    upright: [Option<ExternalRowId>; 2],
    /// The row of the walls of the rut it stands in (`super::walls`), once it has sunk into one.
    #[serde(default)]
    pub(super) walls: Option<ExternalRowId>,
    /// Where its ground was last read from afar (`super::far`), which presses nothing into it, its load there over the last tenth
    /// of a second, N.
    #[serde(default)]
    pub(super) far: Option<f64>,
    /// How sharp the edges of the hard ground it meets are, where the scene says so, and that of the one it met last.
    #[serde(default)]
    told: Option<Edge>,
    #[serde(default)]
    edge: Edge,
    /// Where a kerb bears on its side, from its middle, and which way that is, where one does.
    #[serde(default)]
    bears: Option<(DVec3, DVec3)>,
    /// What its rows hold for the coming step, where it has looked ahead ([`Self::foresee`]) and not set it yet: never at the end of a step, so no save
    /// has it.
    #[serde(skip)]
    foreseen: Option<Box<Seen>>,
}

/// What a tyre's look at the ground found for the coming step.
#[derive(Clone, Debug, PartialEq)]
struct Seen {
    /// Its wheel over the ground, its right, and what stands upright against it; none lying on its side, its rows idle.
    stands: Option<(Wheel, Felt)>,
    found: Option<Found>,
    stood: Option<f64>,
    /// Whether it is on soil, and how fast it spins there, rad/s.
    mud: (bool, f64),
    /// How deep it stands between the walls of its rut, m.
    deep: f64,
    /// Which way the ground's drag holds it back, and by how much, N.
    drag: (DVec3, f64),
}

/// A road that is nowhere: the tyre's rows idle on it.
pub(super) struct Clear;

impl Road for Clear {
    fn under(&self, _: DVec3) -> Option<RoadPoint> {
        None
    }
}

impl GroundTyre {
    /// A tyre of `size` at gauge pressure `pressure` on `wheel`, which spins about `axle` (its own frame) on the hinge
    /// `hub`, numbered `id` in the terrain's commits. Its rows are added to `world`, holding nothing until
    /// [`Self::prepare`] finds its ground.
    ///
    /// # Errors
    ///
    /// The world's refusal of a row, as [`Tyre::new`]'s.
    pub fn new(
        world: &mut World,
        (wheel, hub, id): (BodyId, JointId, u32),
        axle: DVec3,
        size: Generated,
        pressure: Pascals,
    ) -> Result<Self, JointError> {
        let tyre = Tyre::new(world, (wheel, hub), axle, size, pressure)?;
        let pose = world.pose(wheel).ok_or(JointError::NoSuchBody)?;
        let side = RowSide::Body { body: wheel, force: DVec3::X, point: pose.position, moment: DVec3::ZERO };
        let resist = world.add_external_row(&[side], ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 })?;
        let (way, upright) = (1.0, [None; 2]);
        Ok(Self {
            tyre,
            id,
            sub: 0,
            resist,
            way,
            found: None,
            stood: None,
            bore: 0.0,
            polish: 0.0,
            upright,
            walls: None,
            far: None,
            told: None,
            edge: Edge::KERB,
            bears: None,
            foreseen: None,
        })
    }

    /// The tyre.
    #[must_use]
    pub const fn tyre(&self) -> &Tyre {
        &self.tyre
    }

    /// The tyre, to brake it or set its carcass's temperature.
    pub fn tyre_mut(&mut self) -> &mut Tyre {
        &mut self.tyre
    }

    /// Its number in the terrain's commits.
    #[must_use]
    pub const fn id(&self) -> u32 {
        self.id
    }

    /// What the ground answered for this step.
    #[must_use]
    pub fn found(&self) -> Option<&PatchSample> {
        self.found.as_ref().map(|f| &f.sample)
    }

    /// The grip of the road it stood on this step over the reference road's: its film's, its ice's and snow's; one on
    /// soil, which its tread shears instead.
    #[must_use]
    pub fn road_grip(&self) -> Option<f64> {
        self.found.as_ref().map(|f| f.plane.road.grip)
    }

    /// How deep the floor it stands on lies under the virgin ground this step.
    #[must_use]
    pub fn sinkage(&self) -> Meters {
        let z = self.found.filter(|f| !f.ledge).map_or(0.0, |f| f.datum - f.plane.road.point.y);
        Meters::new(z.max(0.0))
    }

    /// How high the floor it stands on lies, under its wheel's middle; none in the air. Its [`GroundTyre::sinkage`] is under the top of the layer that bears it, which is not the ground's where it has broken through one.
    #[must_use]
    pub fn floor(&self) -> Option<Meters> {
        self.found.as_ref().map(|f| f.plane.road.point.y).map(Meters::new)
    }

    /// The compaction resistance's force along its heading over the last step.
    #[must_use]
    pub fn compaction(&self, world: &World) -> Option<Newtons> {
        world.external_row_force(self.resist).map(Newtons::new)
    }

    /// Its lugs as they stand out of the mud between them; none for a road tyre.
    pub(super) fn lugs(&self) -> Option<Lugs> {
        let size = &self.tyre.size;
        let high = Meters::new(size.lugs.value() * self.tyre.mud.open());
        (high.value() > 0.0).then_some(Lugs { tread: size.tread, high, share: size.land })
    }

    /// What its lugs' dents in the soil `onto` which it comes hold it back with, at its `pressure` on the ground: their work over a smooth tread's on each of the points, `floor` the tread's
    /// there (`kn_tyre::soft::Lugs`).
    fn dents(&self, ground: &Ground, onto: &[Ahead; 4], (pressure, floor): (Pascals, impl Fn(CellPos) -> f64)) -> f64 {
        let Some(lugs) = self.lugs() else { return 0.0 };
        let works = |&Ahead { cell, datum, yielded }: &Ahead| {
            let bank = crossed(ground, cell, datum.value(), floor(cell)).last()?;
            let held = (yielded.value() - bank.top) * bank.lean;
            let bears = Pascals::new(pressure.value().min(bank.pressure(lugs.tread).value()));
            Some(lugs.work(&bank.law, Meters::new(held.max(0.0)), bears))
        };
        // Neighbours of a narrow tread's points lie in one cell.
        let mut last: Option<(CellPos, Option<f64>)> = None;
        let each = onto.iter().filter_map(|at| match last {
            Some((cell, work)) if cell == at.cell => work,
            _ => last.insert((at.cell, works(at))).1,
        });
        lugs.tread.value() * each.sum::<f64>() / 4.0
    }

    /// What the ground `onto` which it comes holds it back with, pressed down to its floor `under` each cell: its compaction and its lugs' dents in it.
    fn comes_onto(&self, ground: &Ground, onto: &[Ahead; 4], presses: Presses, under: impl Fn(CellPos) -> f64) -> f64 {
        // What is packed too hard for it it climbs: it presses that no further than its own ground pressure does, down to its floor or not.
        let low = onto.map(|a| {
            let floor = under(a.cell);
            let packed = a.yielded.value() > 0.0 && a.datum.value() - a.yielded.value() > floor;
            let held = || presses.holds(ground, &ground.spot(a.cell), floor);
            (a.cell, if packed { held().unwrap_or(floor) } else { floor })
        });
        let low = |cell| low.iter().find(|(c, _)| *c == cell).map_or_else(|| under(cell), |(_, low)| *low);
        let compacts = compaction_ahead(ground, onto, presses.width, |cell, _| Meters::new(low(cell))).value();
        compacts + self.dents(ground, onto, (presses.pressure, low))
    }

    /// The drag of what lies on the ground: the snow at `at`, its lanes laid along `right` ([`super::snow::drag`]), and
    /// water `depth` deep at `speed` ([`kn_tyre::wet::drag`]).
    pub(super) fn cover(&self, ground: &Ground, (at, right): (DVec3, DVec3), (depth, speed): (Meters, f64)) -> f64 {
        let width = self.tyre.size.tread;
        let tread = self.tyre.life().map_or(&NEW_TREAD, Life::tread);
        let onset = hydroplaning_speed(Pascals::new(self.tyre.pressure), depth, drainage(tread));
        let water = drag(depth, width, MetersPerSecond::new(speed), onset).value();
        super::snow::drag(ground, (at, right), width) + water
    }

    /// How deep under the `datum` at its wheel's middle, now `centre`, it stands where it stood at the end of the last step, on that
    /// step's floor run on along its slope; none in the soil then. Kept as a depth it followed the datum: over a thin lift whose bed
    /// remembers its roller that steps by 0.3 m from cell to cell, and threw the tyre up or dug it in by as much.
    fn stands_on(&self, centre: DVec3, datum: f64) -> Option<f64> {
        let (stood, found) = self.stood.zip(self.found.as_ref())?;
        let [x, _, z] = found.query.centre.map(Meters::value);
        let was = plane_height((DVec3::new(x, found.datum, z), found.plane.road.normal.to_array()), centre).value();
        Some((stood + datum - was).max(0.0))
    }

    /// The virgin ground it rests on: the lanes of `points` that bear it ([`rested`]), else the plane through all that `found`
    /// answered `query`. Its wheel's middle is `centre`, the field slopes by `along` and `across` there, and it `presses` so hard.
    fn rests(
        &self,
        ground: &Ground,
        (query, found, points): (&PatchQuery, &PatchSample, &[GroundPoint]),
        (centre, [along, across]): (DVec3, [f64; 2]),
        presses: Presses,
    ) -> Virgin {
        let size = self.tyre.size;
        let lowest = centre.y - size.free.value();
        let wrap = size.spring.deflection(size.rated, Pascals::new(self.tyre.pressure)).value();
        let (forward, right) = (DVec3::from_array(query.forward), DVec3::from_array(query.right));
        rested(
            (points, &found.point_loose, |g: &GroundPoint, floor: f64| {
                presses.lip(ground, &ground.spot(g.cell), floor).is_some()
            }),
            (forward, right, self.way),
            (along, across, (lowest, wrap)),
        )
        .unwrap_or_else(|| virgin_of(points, query, found))
    }

    /// Sets the rows for the coming step from what lies under the patch on `ground`. False where the wheel is gone or
    /// the world refused a row.
    pub fn prepare(&mut self, world: &mut impl Burden, ground: &Ground) -> bool {
        let Some(seen) = self.foreseen.take().or_else(|| self.look(world.world(), ground)) else { return false };
        let hold = |cap: f64| ExternalKind::Bounded { cap: cap.max(0.0), slope: 0.0, rate: 0.0 };
        let (Some((rides, felt)), Some(found)) = (seen.stands, seen.found) else {
            (self.found, self.stood) = (None, None);
            return world.set_external_row(self.resist, hold(0.0)) && self.tyre.prepare(world, &Clear);
        };
        if !self.stops(world, &rides, &felt) {
            return false;
        }
        (self.far, self.stood, self.found) = (None, seen.stood, Some(found));
        // The compaction resists along the ground.
        let (force, resist) = seen.drag;
        let side = [RowSide::Body { body: self.tyre.wheel, force, point: rides.centre, moment: DVec3::ZERO }];
        let touching = self.tyre.prepare_held(world, &found.plane, found.cap);
        self.muddied(world.world(), seen.mud.0.then_some((ground, rides.centre)), seen.mud.1);
        touching
            && self.walled(world, &found.sample, rides.right, seen.deep)
            && world.set_external_row_sides(self.resist, &side)
            && world.set_external_row(self.resist, hold(if self.tyre.state.touching { resist } else { 0.0 }))
    }

    /// Works out what [`Self::prepare`] sets for the coming step without touching the world, so many tyres can look at the ground
    /// at once. The next `prepare` sets it as it was found: neither the wheel nor the ground may move between the two.
    pub fn foresee(&mut self, world: &World, ground: &Ground) {
        if self.foreseen.is_none() {
            self.foreseen = self.look(world, ground);
        }
    }

    /// [`Self::foresee`] for [`Self::prepare_over`] `decks`.
    pub fn foresee_over(&mut self, world: &World, ground: &Ground, decks: &Laid) {
        let on = world.pose(self.tyre.wheel).is_some_and(|p| decks.above(ground, p.position, Shoe::Rubber).is_some());
        self.foreseen = if on { None } else { self.look(world, ground) };
    }

    /// [`Self::prepare_over`] `decks` of all of `tyres`, their looks at the ground taken at once. False where any's is.
    pub fn all_prepare_over(tyres: &mut [Self], world: &mut World, ground: &Ground, decks: &Laid) -> bool {
        let seen: &World = world;
        let least = least(tyres.len(), 40);
        tyres.par_iter_mut().with_min_len(least).for_each(|t| t.foresee_over(seen, ground, decks));
        tyres.iter_mut().map(|t| t.prepare_over(world, ground, decks)).filter(|set| !set).count() == 0
    }

    /// [`Self::foresee`] of all of `tyres`, at once.
    pub fn all_foresee(tyres: &mut [Self], world: &World, ground: &Ground) {
        let least = least(tyres.len(), 40);
        tyres.par_iter_mut().with_min_len(least).for_each(|t| t.foresee(world, ground));
    }

    /// [`Self::foresee`] of all of `tyres` at once, and what [`Self::prepare`] sets of each written down too, for [`World::take`]. One that meets its first wall or kerb,
    /// or comes off a deck, wants rows made in the world and is left to [`Self::prepare_left`].
    #[must_use]
    pub fn all_noted(tyres: &mut [Self], world: &World, ground: &Ground) -> Notes {
        let least = least(tyres.len(), 40);
        let each: Vec<Option<Notes>> = tyres
            .par_iter_mut()
            .with_min_len(least)
            .map(|t| {
                t.foresee(world, ground);
                t.is_made().then(|| {
                    let mut book = Notebook::new(world);
                    let _ = t.prepare(&mut book, ground);
                    book.close()
                })
            })
            .collect();
        Notes::joined(each.into_iter().flatten().collect())
    }

    /// Whether every row that what it has foreseen could want is there.
    fn is_made(&self) -> bool {
        let Some(seen) = &self.foreseen else { return false };
        let upright = |k: usize| self.upright.get(k).is_some_and(Option::is_some);
        self.tyre.deck().is_none()
            && seen
                .stands
                .as_ref()
                .is_none_or(|(_, felt)| (felt.wall == 0.0 || upright(0)) && (felt.side.0 == 0.0 || upright(1)))
            && seen.found.as_ref().is_none_or(|found| !self.wants_walls(&found.sample, seen.deep))
    }

    /// [`Self::prepare`] where [`Self::all_noted`] left it to the world.
    pub fn prepare_left(&mut self, world: &mut World, ground: &Ground) -> bool {
        self.foreseen.is_none() || self.prepare(world, ground)
    }

    /// [`Self::prepare`] of all of `tyres`, their looks at the ground taken at once. False where any's is.
    pub fn all_prepare(tyres: &mut [Self], world: &mut World, ground: &Ground) -> bool {
        Self::all_foresee(tyres, world, ground);
        tyres.iter_mut().map(|t| t.prepare(world, ground)).filter(|set| !set).count() == 0
    }

    /// [`Self::finish`] and [`Self::commits`] of all of `tyres`, found at once, in their order.
    pub fn all_after(tyres: &mut [Self], world: &World, ground: &Ground) -> Vec<Commit> {
        let after = |t: &mut Self| {
            t.finish(world);
            t.commits(world, ground)
        };
        let least = least(tyres.len(), 15);
        let each: Vec<Vec<Commit>> = tyres.par_iter_mut().with_min_len(least).map(after).collect();
        each.into_iter().flatten().collect()
    }

    /// What its rows hold for the coming step, from what lies under the patch on `ground`. None where the wheel is gone.
    fn look(&mut self, world: &World, ground: &Ground) -> Option<Box<Seen>> {
        let wheel = self.tyre.wheel;
        let (pose, (v, w)) = world.pose(wheel).zip(world.velocity(wheel))?;
        let centre = pose.position;
        let axle = pose.rotation * self.tyre.axle;
        let forward = DVec3::Y.cross(axle);
        let forward = DVec3::new(forward.x, 0.0, forward.z).normalize_or_zero();
        if forward == DVec3::ZERO {
            let (mud, drag) = ((false, 0.0), (forward, 0.0));
            return Some(Box::new(Seen { stands: None, found: None, stood: None, mud, deep: 0.0, drag }));
        }
        let right = forward.cross(DVec3::Y);
        // It turns about only when its centre moves at least a 40 µm unit back the other way in a step, as a rolling
        // rigid wheel does (`kn-couple-terrain`'s shoe): slower than that the ground cannot tell it moved.
        let moved = v.dot(forward) * world.settings().step.value();
        self.way *= if moved * self.way <= -UNIT.value() { -1.0 } else { 1.0 };
        let (size, pressure) = (self.tyre.size, Pascals::new(self.tyre.pressure));
        let deflection = size.spring.deflection(Newtons::new(self.tyre.state.spring), pressure);
        let half = half_length(size.free, deflection, size.construction).value();
        let length = (2.0 * half).max(CELL.value());
        let low = centre - DVec3::Y * (size.free.value() - deflection.value());
        let query = self.query(low, (forward, right), length);
        let found = sample(ground, &query);
        if let Some(life) = self.tyre.life_mut() {
            let wet = found.water_depth.value() > STANDING;
            life.set_around(Around { road: found.surface_temp, wet, ..*life.around() });
        }
        let tread = size.tread;
        let soft = soft(&size, pressure);
        let presses = Presses { width: tread, pressure: soft.ground };
        let points = ground_points(ground, &query, &found, tread);
        let slopes = [field(ground, low, forward), field(ground, low, right)];
        let ground_is = self.rests(ground, (&query, &found, &points), (centre, slopes), presses);
        let datum = ground_is.datum.value();
        let on_soil = found.surface_class != SurfaceClass::Rigid && self.under_soil(&found, ground_is.floor.value());
        let middle = CellPos::under(Meters::new(centre.x), Meters::new(centre.z));
        let bank_there = on_soil.then(|| Column::of(ground, middle));
        let layers = |z: f64| bank_there.iter().flat_map(move |b| b.crossed(datum, datum - z));
        let most = found.bearing.embedded;
        let ahead = low + forward * (self.way * (0.5 * length + 0.5 * CELL.value()));
        let onto = on_soil.then(|| ground_ahead(ground, (ahead, right), tread));
        // It stands on its rut's floor, or over it where it has climbed out of it onto the ground ahead.
        let mut depth = datum - ground_is.floor.value();
        if let (Some(onto), Some(stood)) = (&onto, self.stands_on(centre, datum)) {
            let surface = onto.iter().map(|a| bank(ground, a.cell)).sum::<f64>() / 4.0;
            let virgin = plane_height((DVec3::new(centre.x, datum, centre.z), ground_is.normal), ahead).value();
            let carries = |z: f64| carried(layers(z), &soft, most);
            let mean = layers(depth).last().map_or(1.0, |c| (3.0 - c.law.n) / 3.0);
            let from = (stood.min(depth), virgin - surface);
            depth = climbed(from, (size.free.value(), moved.abs(), mean), (carries, self.tyre.state.load)).min(depth);
        }
        if on_soil {
            depth = finished(layers(depth), &soft, most, depth);
        }
        let floor = datum - depth;
        let (rides, felt) = self.feels(ground, (centre, forward, right), (&query, slopes, floor, presses));
        let ledge = felt.road.map(|road| {
            let (point, normal) = rides.plane(road, slopes);
            (point, normal, felt.rock)
        });
        let level = (DVec3::new(centre.x, floor, centre.z), DVec3::from_array(ground_is.normal));
        let (point, normal) = ledge.map_or(level, |(point, normal, _)| (point, normal));
        let onto = onto.filter(|_| ledge.is_none());
        // The floor runs on along the ground's slope to the ground ahead.
        let under = |cell| plane_height((point, ground_is.normal), cell_middle(cell)).value();
        let soil =
            (found.surface_class != SurfaceClass::Rigid && !ledge.is_some_and(|(.., rock)| rock)).then_some(Soil {
                shear: found.shear,
                class: found.surface_class,
                unit_weight: found.bearing.unit_weight,
                climb: climbs(ground, onto.as_ref(), under),
            });
        let grip =
            if soil.is_none() { self.on_rock(&found, filmed(ground, &query, &found), v.dot(forward)) } else { 1.0 };
        let road = RoadPoint {
            point,
            normal,
            grip,
            sliding: Savkoor::DRY,
            young: Pascals::new(ASPHALT_MODULUS),
            poisson: ASPHALT_POISSON,
            soil,
            on: None,
        };
        let plane = Plane { road };
        let beside = Plane { road: RoadPoint { point: level.0, normal: level.1, ..road } };
        let lip = ledge.is_some_and(|(.., rock)| !rock).then_some((beside, presses));
        let (cap, resist) = if let Some(onto) = &onto {
            (carried(layers(depth), &soft, most), self.comes_onto(ground, onto, presses, under))
        } else {
            (f64::INFINITY, 0.0)
        };
        let resist = resist + self.cover(ground, (ahead, right), (found.water_depth, v.dot(forward)));
        let (over, ledge) = (trodden(&points), ledge.is_some());
        Some(Box::new(Seen {
            stands: Some((rides, felt)),
            found: Some(Found { sample: found, query, plane, datum, over, cap, ledge, lip }),
            stood: onto.is_some().then_some(depth),
            mud: (on_soil, w.dot(axle)),
            deep: if onto.is_some() { depth } else { 0.0 },
            drag: ((forward - normal * normal.dot(forward)).normalize_or(forward), resist),
        }))
    }

    /// What the wheel feels of the ledges and walls of `ground` (`super::ledge`): the wheel's middle, its heading and right, its patch's `query`, the
    /// field's `slopes` along and across, its `floor` in the soil and how hard it `presses` it.
    fn feels(
        &self,
        ground: &Ground,
        (centre, forward, right): (DVec3, DVec3, DVec3),
        (query, slopes, floor, presses): (&PatchQuery, [f64; 2], f64, Presses),
    ) -> (Wheel, Felt) {
        // The cams stand apart as the patch is long under the tyre's nominal load (§174).
        let size = self.tyre.size;
        let nominal = size.spring.deflection(size.load.nominal_load, size.placard);
        let half = half_length(size.free, nominal, size.construction);
        let (width, travel) = (size.width.value(), size.spring.rim_travel.value());
        let rides = Wheel { centre, forward, right, free: size.free.value(), half, width, travel };
        let lanes = [0, 1, 2, 3].map(|k| query.sample_offsets.get(k).map_or(0.0, |o| o.1.value()));
        let felt = felt(ground, &rides, lanes, (slopes, floor, presses));
        (rides, felt)
    }

    /// Sets the rows of the wall the wheel `rides` into and of the kerb against its side (`super::ledge`). The wall pushes it
    /// back by its spring, as the road does; the kerb by its carcass's side stiffness, and by its rim past the sidewall's
    /// bulge. False if the world refused one.
    fn stops(&mut self, world: &mut impl Burden, rides: &Wheel, felt: &Felt) -> bool {
        let spring = self.tyre.size.spring;
        let pressure = Pascals::new(self.tyre.pressure);
        let (into, (beside, bears)) = (felt.wall, felt.side);
        let ahead = Meters::new(into.abs());
        let firm = spring.stiffness(pressure) + if spring.bottomed(ahead) { spring.rim } else { 0.0 };
        let wall = (firm, spring.force(ahead, pressure).value());
        let wall = self.leans(world, 0, (rides.forward * -into.signum(), DVec3::ZERO), (into != 0.0).then_some(wall));
        let past = beside.abs() - BULGE * rides.width;
        let soft = self.tyre.stiffness.spring[1];
        let kerb = (soft + if past > 0.0 { spring.rim } else { 0.0 }, soft * beside.abs() + spring.rim * past.max(0.0));
        let low = DVec3::Y * (bears - rides.centre.y);
        self.edge = self.told.unwrap_or(if felt.split { Edge::SPLIT } else { Edge::KERB });
        self.bears = (beside != 0.0).then_some((low, rides.right));
        wall && self.leans(world, 1, (rides.right * -beside.signum(), low), (beside != 0.0).then_some(kerb))
    }

    /// How sharp the kerbs and the ledges it meets are. Untold, a cast kerb's, or a split one's where the ground beside it was broken out.
    pub const fn set_edge(&mut self, edge: Edge) {
        self.told = Some(edge);
    }

    /// After the step: the kerb against its side scores it as deep as it was pushed onto it, as far as its side went along it as it rolled or was dragged (`kn_tyre::gas`).
    pub(super) fn rubbed(&mut self, world: &World) {
        let (Some((low, right)), [_, Some(row)]) = (self.bears, self.upright) else { return };
        let (wheel, size) = (self.tyre.wheel, self.tyre.size);
        let bite = self.edge.bites(Newtons::new(world.external_row_force(row).unwrap_or(0.0)));
        let (Some((v, w)), true) = (world.velocity(wheel), bite.value() > 0.0) else { return };
        let went = (v + w.cross(low)).dot(right.cross(DVec3::Y)).abs() * world.settings().step.value();
        if let Some(life) = self.tyre.life_mut() {
            life.score(&size, bite, Meters::new(went), self.edge.half);
        }
    }

    /// Sets the wheel's row `k` against something upright, made where it first meets one: pushed along `way` at `low` from its
    /// centre with a stiffness and by a load, or not at all.
    pub(super) fn leans(
        &mut self,
        world: &mut impl Burden,
        k: usize,
        (way, low): (DVec3, DVec3),
        push: Option<(f64, f64)>,
    ) -> bool {
        let Some(slot) = self.upright.get_mut(k) else { return false };
        if push.is_none() && slot.is_none() {
            return true;
        }
        let wheel = self.tyre.wheel;
        let Some(point) = world.pose(wheel).map(|p| p.position) else { return false };
        let side = [RowSide::Body { body: wheel, force: way, point, moment: low.cross(way) }];
        if slot.is_none() {
            *slot = world.whole().and_then(|world| world.add_external_row(&side, IDLE_NORMAL).ok());
        }
        let Some(row) = *slot else { return false };
        let kind = push.map_or(IDLE_NORMAL, |(stiffness, load)| ExternalKind::Compliant {
            stiffness,
            damping: 2.0 * WALL_DAMPING * libm::sqrt(stiffness * load / GRAVITY),
            position: -load / stiffness,
            least: 0.0,
            most: f64::INFINITY,
        });
        world.set_external_row_sides(row, &side) && world.set_external_row(row, kind)
    }

    /// The share of the reference road's grip rock and paving hold under the weather's film, the wheel's middle going at
    /// `rolling`, m/s: its water by the tread's wet grip and hydroplaning (its own tread's, as worn as it is, where it has one),
    /// the `mud` on it, as wet as that is, and its ice and snow by `kn_tyre::road` (`terrain.md` §5.1, the tyre owns μ; `docs/decisions.md` §348 and §372).
    pub(super) fn on_rock(&self, found: &PatchSample, (mud, wet): (Meters, f64), rolling: f64) -> f64 {
        let tread = self.tyre.life().map_or(&NEW_TREAD, Life::tread);
        let pressure = Pascals::new(self.tyre.pressure);
        let wetted = grip(tread, found.water_depth, pressure, MetersPerSecond::new(rolling));
        wetted.min(mud_grip(tread, mud, wet, found.texture.macro_depth))
            * road_grip(
                found.water_depth,
                found.ice_film,
                (found.snow_depth, found.snow_glaze),
                found.texture.macro_depth,
                self.tyre.life().map_or_else(Shod::default, Life::shod),
            )
    }

    /// [`Self::prepare`] with decks over the ground (`crate::Decks`): over one that lies higher than the ground under its
    /// middle it stands on the deck and leaves the ground alone.
    pub fn prepare_over(&mut self, world: &mut World, ground: &Ground, decks: &Laid) -> bool {
        let Some(pose) = world.pose(self.tyre.wheel) else { return false };
        let Some(road) = decks.above(ground, pose.position, Shoe::Rubber) else { return self.prepare(world, ground) };
        (self.found, self.stood) = (None, None);
        if let (Some(pose), Some((_, w))) = (world.pose(self.tyre.wheel), world.velocity(self.tyre.wheel)) {
            self.muddied(world, None, w.dot(pose.rotation * self.tyre.axle));
        }
        let free = ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };
        world.set_external_row(self.resist, free) && self.tyre.prepare(world, &Plane { road })
    }

    /// Its lugs over the coming step, turning at `spin` rad/s on the soil of a ground under a point, or on none: they
    /// pack with mud or throw it out ([`kn_tyre::soft::Mud`]), and hard ground rubs it out of them.
    fn muddied(&mut self, world: &World, on: Option<(&Ground, DVec3)>, spin: f64) {
        let hard = on.is_none();
        let on = on.filter(|_| self.tyre.state.touching).and_then(|(ground, at)| {
            let cell = CellPos::under(Meters::new(at.x), Meters::new(at.z));
            let kind = ground.kind_at(cell, ground.solid_units(cell))?;
            Some((kind, f64::from(ground.moisture(cell)) / 255.0))
        });
        let size = self.tyre.size;
        let turns = (spin, world.settings().step.value());
        self.tyre.mud.turn((size.lugs, size.free), on, turns);
        if hard && self.tyre.state.touching {
            self.tyre.mud.rub(turns);
        }
    }

    /// Whether soil is left between `floor` and the bedrock under the patch `found` answered for: more than a 40 µm
    /// unit of it. Where none is, the bedrock carries the tyre.
    fn under_soil(&self, found: &PatchSample, floor: f64) -> bool {
        let rock = found.surface_height.value() - found.bedrock_clearance.value();
        self.tyre.size.free.value() > 0.0 && floor - rock > UNIT.value()
    }

    /// After the step: the tyre's own state read back ([`Tyre::finish`]).
    pub fn finish(&mut self, world: &World) {
        self.rubbed(world);
        self.tyre.finish(world);
    }

    /// The query for a patch `length` long centred under `low` along `forward`: sixteen points on a 4 × 4 grid,
    /// four lanes across the tread and four rows along it.
    pub(super) fn query(&self, low: DVec3, (forward, right): (DVec3, DVec3), length: f64) -> PatchQuery {
        let width = self.tyre.size.tread.value();
        // The lanes across stand where the rut the tread presses will reach: the terrain presses a cell whose centre
        // lies under the tread (`kn_terrain::plane_rut_edits`), so a lane at most half a cell inside the tread's edge
        // reads a cell the tread presses. Read at three eighths of a tread spanning two cells and a part of a third,
        // the outer lanes fell in cells the rut never reached, on which its berms lay; the tread rested on them at no
        // sinkage, carried nothing and fell through the soil (C1, `docs/decisions.md` §484). Wider treads keep their
        // lanes at three eighths of their width, already inside.
        let lanes = width.min((width - CELL.value()).max(0.0) / 0.75);
        let mut sample_offsets = [(Meters::new(0.0), Meters::new(0.0)); MAX_SAMPLES];
        let quarters = [-0.375, -0.125, 0.125, 0.375];
        // Along it the trailing half's nearer row stands under the wheel's middle: the cell there is pressed however
        // short the patch, and the tyre stands on its step until its centre passes the edge (`rested`). Read a quarter
        // behind, a tyre let down on gravel, its patch still a cell long, pressed the one cell under its middle, read
        // its floor off the cell behind, never pressed, and fell through the gravel at no load (§518).
        let rows = if self.way > 0.0 { [-0.375, 0.0, 0.125, 0.375] } else { [-0.375, -0.125, 0.0, 0.375] };
        let grid = rows.iter().flat_map(|&f| quarters.iter().map(move |&r| (f, r)));
        for (o, (f, r)) in sample_offsets.iter_mut().zip(grid) {
            *o = (Meters::new(f * length), Meters::new(r * lanes));
        }
        PatchQuery {
            owner: ContactOwner(u64::from(self.id)),
            sub_id: 0,
            centre: low.to_array().map(Meters::new),
            forward: forward.to_array(),
            right: right.to_array(),
            length: Meters::new(length),
            width: Meters::new(width),
            grouser_height: self.tyre.size.lugs,
            sample_offsets,
            sample_count: u8::try_from(MAX_SAMPLES).unwrap_or(u8::MAX),
        }
    }
}

/// How far over the ground as it first lay the virgin datum of `points` stands, m, in the mean ([`Found::over`]).
fn trodden(points: &[GroundPoint]) -> f64 {
    let count = f64::from(u32::try_from(points.len().max(1)).unwrap_or(1));
    points.iter().map(|p| p.datum.value() - p.lay.value()).sum::<f64>() / count
}

/// The bank's height on `cell`.
fn bank(ground: &Ground, cell: CellPos) -> f64 {
    i32::try_from(ground.solid_units(cell)).map_or(0.0, f64::from) * UNIT.value()
}

/// How high the ground a tyre comes `onto` stands over its rut's floor there, `under`, in the mean: its tread wraps it.
fn climbs(ground: &Ground, onto: Option<&[Ahead; 4]>, under: impl Fn(CellPos) -> f64) -> Meters {
    let over = onto.into_iter().flatten().map(|a| bank(ground, a.cell) - under(a.cell)).sum::<f64>();
    Meters::new((over / 4.0).max(0.0))
}

/// The field's own slope along the level direction `toward` at `at`: the ground as it lay before any tool or wheel cut
/// or pressed it, read a cell either side, so it spans two cells.
pub(super) fn field(ground: &Ground, at: DVec3, toward: DVec3) -> f64 {
    let height = |p: DVec3| {
        let cell = CellPos::under(Meters::new(p.x), Meters::new(p.z));
        i32::try_from(ground.original_units(cell)).map_or(0.0, f64::from) * UNIT.value()
    };
    let step = toward * CELL.value();
    (height(at + step) - height(at - step)) / (2.0 * CELL.value())
}

/// The height of the ground's top under `at`, m: its cell's, carried from the cell's middle along the field's own slope.
pub(super) fn height(ground: &Ground, at: DVec3, forward: DVec3, right: DVec3) -> f64 {
    let cell = CellPos::under(Meters::new(at.x), Meters::new(at.z));
    let off = at - cell_middle(cell);
    ground.surface(cell) + field(ground, at, forward) * off.dot(forward) + field(ground, at, right) * off.dot(right)
}
