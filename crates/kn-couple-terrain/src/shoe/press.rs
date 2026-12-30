//! A shoe or a rigid wheel pressing the ground (`terrain.md` §5, §6.2 item 2; `docs/decisions.md` §142, §144).
//!
//! Each step the contact asks the ground what lies under its patch ([`kn_terrain::sample`]) and stands on it through
//! three rows:
//! - **Support**, vertical: a crush row ([`ExternalKind::Crush`]) whose gap is the contact's lowest point over the
//!   sampled surface and whose cap is the load the soil carries at the contact's depth `z` under the ground's virgin
//!   datum ([`super::soil`]): on a flat shoe `A · min(p_virgin(z), q_u)` (Bekker, *Introduction to Terrain-Vehicle
//!   Systems*, 1969; Wong, *Theory of Ground Vehicles*, 4th ed., 2008, §2.2, §2.4), on a rigid wheel of radius `r`
//!   and width `b` Bekker's `W = b √(2 r z) (3 − n) p_virgin(z) / 3` (Wong 2008, §4.1, eq. 4.4), its mean pressure no
//!   more than `q_u`. The soil yields at that load and holds any lighter one still; it pushes nothing back out, so
//!   unloading is rigid (the plastic limit `k_u → ∞` of Wong's unloading line: where it was measured, sand and snow
//!   come back a millimetre or two and a bog 8 % of its rut, `docs/decisions.md` §778). Its stroke is the soil left
//!   over bedrock, where it stops dead.
//! - **Shear**, level across the contact at its lowest point: holds its sideways slip at zero up to the soil's
//!   Mohr–Coulomb strength over the patch, `A c + N tan φ` (Coulomb 1776; Wong 2008, §2.5), `N` the support's force
//!   as the step is solved (`World::tie_friction`, #112).
//! - **Resistance**, level along the contact: holds its travel up to the compaction resistance of the ground it rolls
//!   onto, `b k (z^(n+1) − s^(n+1)) / (n + 1)` (Bekker 1956; Wong 2008, eq. 2.49), `s` the depth that ground has
//!   already yielded (so a wheel in a rut pays only for what it presses deeper). A drive past it moves on against it.
//!
//! On a hill the rows lie along it ([`super::lie`]): the support along its normal, the shear and the resistance in its
//! plane; the depth `z` is along the normal, as Bekker's plates were pressed, a wheel's lowest point is the point of its
//! rim nearest the hill, and a shoe's rut lies along the hill (issue #136).
//!
//! A shoe's rows act at its patch's centre; a free-rolling wheel's support and resistance act at its axle, through
//! which a rigid wheel's ground force passes. One contact carries no moment: a body stands on several.
//!
//! A belly pan ([`Shoe::pan`]) is a shoe of bare steel that a machine drags: its sideways row and its resistance hold it
//! by the soil's friction and adhesion on steel instead (`A c_a + N tan δ`; Hettiaratchi, Witney & Reece 1966, the
//! soil-tool interface), the resistance over the ground's compaction.
//!
//! After the step, where the support carried a load, the contact commits its patch: the rut is pressed to its lowest
//! point and its soil pushed to the berms ([`kn_terrain::rut_edits`]), and the ground remembers the virgin pressure at
//! the depth reached (capped by `q_u`). So the sinkage lives in the ground: the next wheel in the rut finds the rut
//! floor as the surface and the remembered pressure as its depth, and a load no greater than the one that made the rut
//! sinks no further (Holm 1969, multi-pass).

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyId, Burden, ExternalKind, ExternalRowId, JointError, Pose, RowSide, World};
use kn_terrain::{
    Ahead, Commit, Edit, compaction_ahead, firm_beside, founded, ground_ahead, one_rut_edit, plane_rut_edits,
    remembered_on, rim_rut_edits, rolled_edits, rut_floor, sample, snow_ahead,
};
use kn_terrain_contact::{ContactOwner, MAX_SAMPLES, PatchCommit, PatchQuery, PatchSample};
use kn_terrain_soil::Bekker;
use kn_terrain_world::{CELL, CellPos, GRAVITY, UNIT, World as Ground, least};
use kn_units::{Meters, MetersPerSecond, Newtons, Pascals, Radians};
use rayon::prelude::*;

use super::lie::{Lie, middle, units_m};
use super::soil::{Face, Patch, bedrock, carried_load, climb, datum_of, level, settled};

/// A support row's gap when it has nothing under it: far past any step's motion.
const IDLE: f64 = 1e6;

/// How much of its track a contact leaves in the ground (`docs/decisions.md` §1652).
///
/// A contact always stands on the ground the same way: its support, shear and resistance come from what the ground
/// answered ([`Shoe::foresee`]), whichever level this is. What the level changes is the track left behind: at
/// [`Self::Full`] every cell under the contact is cut to the rim or the plane over it, its soil pushed to the berms
/// and its own pressure remembered, and the contact's kneading, tread-in and bearing faces go with it; at
/// [`Self::Simple`] one cell is cut, under the contact's lowest point, with the same berms and the same remembered
/// pressure. A rut already cut is never redrawn, so a vehicle coming near keeps the tracks it laid far off and lays
/// full ones from then on.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum TrackDetail {
    /// Every cell the contact covers, with everything else it leaves behind.
    #[default]
    Full,
    /// One cell under its lowest point, for a contact nobody is near enough to look at.
    Simple,
}

impl TrackDetail {
    /// Whether it is the full track.
    #[must_use]
    pub const fn is_full(self) -> bool {
        matches!(self, Self::Full)
    }
}

/// A shoe or a rigid wheel on a body.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Shoe {
    id: u32,
    body: BodyId,
    /// A shoe's patch centre, or a wheel's axle, in the body's frame.
    local: DVec3,
    /// A shoe's length along the body's `x`; a wheel's radius.
    length: f64,
    /// Across the body's `z`.
    width: f64,
    /// A wheel, or a flat shoe.
    wheel: bool,
    /// A bare steel pan a machine drags over the soil, rather than a shoe that shears it.
    pan: bool,
    /// Support, shear and resistance.
    rows: [ExternalRowId; 3],
    /// What the ground answered for the coming step, and the patch it was asked for.
    found: Option<(PatchSample, Patch)>,
    /// The ground the patch stands on, its sample points' cells, and a point on that ground's virgin datum. See
    /// [`super::soil::datum_of`].
    ground: Option<([CellPos; MAX_SAMPLES], DVec3)>,
    /// The hill it stands on this step.
    lie: Lie,
    /// The height of the datum the contact's depth was measured from this step, over its lowest point.
    datum: f64,
    /// How high the firm ground beside the patch stood over the datum this step ([`Face::beside`]).
    beside: f64,
    /// The mean pressure the soil bore at most under the contact this step, its bearing capacity at its depth, Pa.
    capacity: f64,
    /// The depth the contact stood at under the datum last step.
    depth: f64,
    /// Which way along its heading it rolls: `1` or `-1`.
    way: f64,
    /// How far it has gone along its heading, ahead less back, m.
    ran: f64,
    /// A wheel's steering angle about the body's `y`, from the body's `x`, radians.
    steer: f64,
    /// How many times its load it presses with at its hardest, shaken, and the part of a step's kneading it owes the soil.
    pounds: f64,
    owed: f64,
    sub: u32,
    /// The floor of the furrow it runs in, m, where it runs in one.
    #[serde(default)]
    floor: Option<f64>,
    /// How much of its track it leaves in the ground.
    #[serde(default)]
    detail: TrackDetail,
    /// What its rows hold for the coming step, where it has looked ahead ([`Self::foresee`]) and not put it in the world yet: never at the end of a
    /// step, so no save has it.
    #[serde(skip)]
    foreseen: Option<Holds>,
}

/// What a contact's rows hold for a step: the support's, the shear's and the resistance's.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Holds {
    /// Each row's force and moment, N and N m a newton of it, about `at`.
    ways: [(DVec3, DVec3); 3],
    at: DVec3,
    kinds: [ExternalKind; 3],
    /// The shear's friction on the support's force as the step is solved, and what it holds besides, N.
    friction: Option<(f64, f64)>,
}

impl Shoe {
    /// A flat shoe on `body`, numbered `id` in the terrain's commits: its patch centred at `local` in the body's frame,
    /// `size` long along the body's `x` and wide along its `z`. Its rows are added to `world`, holding nothing yet.
    ///
    /// # Errors
    ///
    /// The world's refusal of a row: a body not in it, or a size that is not positive.
    pub fn new(
        world: &mut World,
        (body, id): (BodyId, u32),
        local: DVec3,
        size: [Meters; 2],
    ) -> Result<Self, JointError> {
        Self::make(world, (body, id), local, size, false)
    }

    /// A steel pan on `body`, a machine's belly: a flat shoe ([`Self::new`]) that slides on the soil along itself and
    /// across, held by the soil's friction and adhesion on steel.
    ///
    /// # Errors
    ///
    /// The world's refusal of a row: a body not in it, or a size that is not positive.
    pub fn pan(
        world: &mut World,
        (body, id): (BodyId, u32),
        local: DVec3,
        size: [Meters; 2],
    ) -> Result<Self, JointError> {
        Ok(Self { pan: true, ..Self::make(world, (body, id), local, size, false)? })
    }

    /// A rigid wheel on `body`, numbered `id`: its axle at `local` in the body's frame, rolling along the body's `x`
    /// until steered ([`Self::steer`]), `radius` and `width` across. Its rows are added to `world`, holding nothing
    /// yet.
    ///
    /// # Errors
    ///
    /// The world's refusal of a row: a body not in it, or a size that is not positive.
    pub fn wheel(
        world: &mut World,
        (body, id): (BodyId, u32),
        local: DVec3,
        [radius, width]: [Meters; 2],
    ) -> Result<Self, JointError> {
        Self::make(world, (body, id), local, [radius, width], true)
    }

    fn make(
        world: &mut World,
        (body, id): (BodyId, u32),
        local: DVec3,
        size: [Meters; 2],
        wheel: bool,
    ) -> Result<Self, JointError> {
        let [length, width] = size.map(Meters::value);
        if !(length > 0.0 && width > 0.0 && local.is_finite()) {
            return Err(JointError::BadExternalRow);
        }
        let pose = world.pose(body).ok_or(JointError::NoSuchBody)?;
        let point = pose.transform_point(local);
        let side = |force: DVec3| RowSide::Body { body, force, point, moment: DVec3::ZERO };
        let held = ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };
        let support =
            world.add_external_row(&[side(DVec3::Y)], ExternalKind::Crush { gap: IDLE, cap: 0.0, stroke: 0.0 })?;
        let shear = world.add_external_row(&[side(level(pose.rotation * DVec3::Z))], held)?;
        let resist = world.add_external_row(&[side(level(pose.rotation * DVec3::X))], held)?;
        let rows = [support, shear, resist];
        Ok(Self {
            id,
            body,
            local,
            length,
            width,
            wheel,
            pan: false,
            rows,
            found: None,
            ground: None,
            lie: Lie::LEVEL,
            datum: 0.0,
            beside: 0.0,
            capacity: 0.0,
            depth: 0.0,
            way: 1.0,
            ran: 0.0,
            steer: 0.0,
            pounds: 1.0,
            owed: 0.0,
            sub: 0,
            floor: None,
            detail: TrackDetail::Full,
            foreseen: None,
        })
    }

    /// How much of its track it leaves in the ground from the next commit on: the owner sets it each step from how
    /// near the contact is to whoever is watching. What is already cut stays as it is, so nothing changes under a
    /// track already laid.
    pub const fn detail(&mut self, detail: TrackDetail) {
        self.detail = detail;
    }

    /// How much of its track it leaves.
    #[must_use]
    pub const fn track(&self) -> TrackDetail {
        self.detail
    }

    /// Shakes it from the next step so that its blows press `times` its load (1 for none): it sinks until the soil carries the blows, and
    /// kneads what is laid under it as hard as they are and for as much of the time as leaves its load on the mean.
    pub const fn pound(&mut self, times: f64) {
        self.pounds = if times > 1.0 && times.is_finite() { times } else { 1.0 };
    }

    /// Its number in the terrain's commits.
    #[must_use]
    pub const fn id(&self) -> u32 {
        self.id
    }

    /// The body it is on.
    #[must_use]
    pub const fn body(&self) -> BodyId {
        self.body
    }

    /// Its place in its body's frame: a shoe's patch centre, a wheel's axle.
    #[must_use]
    pub const fn local(&self) -> DVec3 {
        self.local
    }

    /// A shoe's length and width; a wheel's radius and width.
    #[must_use]
    pub const fn size(&self) -> [Meters; 2] {
        [Meters::new(self.length), Meters::new(self.width)]
    }

    /// Where it stands now: its place in its body's frame, facing the way a wheel is steered.
    #[must_use]
    pub fn place(&self, world: &World) -> Option<Pose> {
        let turn = DQuat::from_rotation_y(self.steer);
        Some(world.pose(self.body)?.compose(&Pose::new(self.local, turn)))
    }

    /// How far it has gone over the ground along its heading, ahead less back: over its radius, how far a wheel has rolled.
    #[must_use]
    pub const fn ran(&self) -> Meters {
        Meters::new(self.ran)
    }

    /// How fast it goes along its heading now.
    #[must_use]
    pub fn pace(&self, world: &World) -> MetersPerSecond {
        let pace = self.frame(world).map_or(0.0, |[at, forward, _]| self.travel(world, self.lowest(at), forward));
        MetersPerSecond::new(pace)
    }

    /// The support's force over the last step.
    #[must_use]
    pub fn force(&self, world: &World) -> Option<Newtons> {
        world.external_row_force(self.rows[0]).map(Newtons::new)
    }

    /// The sideways shear's force over the last step.
    #[must_use]
    pub fn shear(&self, world: &World) -> Option<Newtons> {
        world.external_row_force(self.rows[1]).map(Newtons::new)
    }

    /// The resistance's force along the contact over the last step.
    #[must_use]
    pub fn resistance(&self, world: &World) -> Option<Newtons> {
        world.external_row_force(self.rows[2]).map(Newtons::new)
    }

    /// What the ground answered for this step.
    #[must_use]
    pub fn found(&self) -> Option<&PatchSample> {
        self.found.as_ref().map(|(s, _)| s)
    }

    /// The mean pressure at which the soil under it fails, `q_u` at the depth it stood at over the last step.
    #[must_use]
    pub const fn capacity(&self) -> Pascals {
        Pascals::new(self.capacity)
    }

    /// The point its support acts at (a shoe's patch centre, a wheel's axle), its heading and its lateral axis now
    /// (world), level.
    fn frame(&self, world: &World) -> Option<[DVec3; 3]> {
        let pose = world.pose(self.body)?;
        let at = pose.transform_point(self.local);
        let (sin, cos) = (libm::sin(self.steer), libm::cos(self.steer));
        let (forward, right) = (DVec3::new(cos, 0.0, -sin), DVec3::new(sin, 0.0, cos));
        Some([at, level(pose.rotation * forward), level(pose.rotation * right)])
    }

    /// The contact's lowest point into the hill it stands on: a shoe's own centre, the point of a wheel's rim nearest
    /// the hill.
    fn lowest(&self, at: DVec3) -> DVec3 {
        if self.wheel { at - self.lie.normal() * self.length } else { at }
    }

    /// Turns a wheel about the body's `y` by `angle` from the body's `x`, as a steering axle turns it: it rolls, and
    /// meets its resistance and its sideways shear, along and across its new heading. Its axle stays where it was. A
    /// flat shoe does not turn.
    pub fn steer(&mut self, angle: Radians) {
        if self.wheel && angle.value().is_finite() {
            self.steer = angle.value();
        }
    }

    /// The patch for the coming step: a shoe's own; a wheel's chord `√(2 r z)` from its lowest point toward its travel
    /// at last step's depth `z`, sampled and rutted over at least a cell (the ground's own resolution).
    fn patch(&self, low: DVec3) -> Patch {
        if !self.wheel {
            return Patch { centre: low, length: self.length };
        }
        let chord = libm::sqrt(2.0 * self.length * self.depth.max(0.0));
        Patch { centre: low + self.lie.heading() * (0.5 * self.way * chord), length: chord.max(CELL.value()) }
    }

    /// Which way along `forward` the contact rolls: it turns about only when its lowest point moves at least a 40 µm
    /// unit back the other way in a step. Slower than that the ground cannot tell it has moved, and a wheel standing
    /// still, its velocity only the solver's noise about zero, would turn its front arc onto its own rut and back
    /// each step, and read its depth from the rut.
    fn roll(&mut self, world: &World, low: DVec3, forward: DVec3) {
        let moved = self.travel(world, low, forward) * world.settings().step.value();
        self.ran += moved;
        if moved * self.way <= -UNIT.value() {
            self.way = -self.way;
        }
    }

    /// The body's velocity along `forward` at `point`.
    fn travel(&self, world: &World, point: DVec3, forward: DVec3) -> f64 {
        let (Some(pose), Some((v, w))) = (world.pose(self.body), world.velocity(self.body)) else { return 0.0 };
        (v + w.cross(point - pose.position)).dot(forward)
    }

    /// The query for `patch`: sixteen points on a 4 × 4 grid at the centres of its quarters.
    fn query(&self, patch: Patch, forward: DVec3, right: DVec3) -> PatchQuery {
        let mut sample_offsets = [(Meters::new(0.0), Meters::new(0.0)); MAX_SAMPLES];
        let quarters = [-0.375, -0.125, 0.125, 0.375];
        let grid = quarters.iter().flat_map(|&f| quarters.iter().map(move |&r| (f, r)));
        for (o, (f, r)) in sample_offsets.iter_mut().zip(grid) {
            *o = (Meters::new(f * patch.length), Meters::new(r * self.width));
        }
        PatchQuery {
            owner: ContactOwner(u64::from(self.id)),
            sub_id: 0,
            centre: patch.centre.to_array().map(Meters::new),
            forward: forward.to_array(),
            right: right.to_array(),
            length: Meters::new(patch.length),
            width: Meters::new(self.width),
            grouser_height: Meters::new(0.0),
            sample_offsets,
            sample_count: u8::try_from(MAX_SAMPLES).unwrap_or(u8::MAX),
        }
    }

    /// The cells under the query's sample points.
    fn cells(q: &PatchQuery) -> [CellPos; MAX_SAMPLES] {
        let centre = DVec3::from_array(q.centre.map(Meters::value));
        let (forward, right) = (DVec3::from_array(q.forward), DVec3::from_array(q.right));
        let mut out = [CellPos::new(0, 0); MAX_SAMPLES];
        for (cell, (f, r)) in out.iter_mut().zip(q.sample_offsets.iter().take(usize::from(q.sample_count))) {
            let p = centre + forward * f.value() + right * r.value();
            *cell = CellPos::under(Meters::new(p.x), Meters::new(p.z));
        }
        out
    }

    /// Sets the rows for the coming step from what lies under the patch on `ground`. False where the body is gone or
    /// the world refused a row.
    pub fn prepare(&mut self, world: &mut impl Burden, ground: &Ground) -> bool {
        let Some(holds) = self.foreseen.take().or_else(|| self.look(world.world(), ground)) else { return false };
        let side = |(force, moment)| [RowSide::Body { body: self.body, force, point: holds.at, moment }];
        let mut rows = self.rows.into_iter().zip(holds.ways).zip(holds.kinds);
        let set = rows.all(|((row, way), kind)| {
            world.set_external_row_sides(row, &side(way)) && world.set_external_row(row, kind)
        });
        let [support, sideways, _] = self.rows;
        set && holds
            .friction
            .is_none_or(|(rubs, holds)| world.tie_friction(sideways, support, rubs, Newtons::new(holds)))
    }

    /// Works out what [`Self::prepare`] sets for the coming step without touching the world, so many contacts can look at the ground
    /// at once. The next `prepare` sets it as it was found: neither the body nor the ground may move, nor the wheel be steered, between the two.
    pub fn foresee(&mut self, world: &World, ground: &Ground) {
        self.foreseen = self.look(world, ground);
    }

    /// [`Self::foresee`] of all of `shoes` at once.
    pub fn all_foresee(shoes: &mut [Self], world: &World, ground: &Ground) {
        let least = least(shoes.len(), 20);
        shoes.par_iter_mut().with_min_len(least).for_each(|s| s.foresee(world, ground));
    }

    /// [`Self::prepare`] of all of `shoes`, their looks at the ground taken at once. False where any's is.
    pub fn all_prepare(shoes: &mut [Self], world: &mut World, ground: &Ground) -> bool {
        Self::all_foresee(shoes, world, ground);
        shoes.iter_mut().map(|s| s.prepare(world, ground)).filter(|set| !set).count() == 0
    }

    /// [`Self::commits`] of all of `shoes`, found at once, in their order.
    #[must_use]
    pub fn all_commits(shoes: &mut [Self], world: &World, ground: &Ground) -> Vec<Commit> {
        let least = least(shoes.len(), 5);
        let each: Vec<Vec<Commit>> =
            shoes.par_iter_mut().with_min_len(least).map(|s| s.commits(world, ground)).collect();
        each.into_iter().flatten().collect()
    }

    /// What its rows hold for the coming step, from what lies under the patch on `ground`. None where the body is gone.
    fn look(&mut self, world: &World, ground: &Ground) -> Option<Holds> {
        let carried = self.force(world).map_or(0.0, |f| f.value().max(0.0));
        let [at, forward, right] = self.frame(world)?;
        self.lie = Lie::of(ground, at, (forward, right), self.wheel);
        let (lie, n) = (self.lie, self.lie.normal());
        let low = self.lowest(at);
        self.roll(world, low, lie.heading());
        let patch = self.patch(low);
        let query = self.query(patch, forward, right);
        let found = sample(ground, &query);
        // Under the surface the contact has pressed in (the rut's floor is rounded up to a whole unit over it): the
        // soil
        // yielded to where it stands and pushes nothing back out, so it meets it there, not at the surface. The bedrock
        // under the soil does not yield: the stroke is the way from the contact, or the surface where that is lower,
        // down
        // to the highest bedrock under the patch, and where the contact stands below the bedrock itself the row's gap
        // is
        // that overlap, pushed out as a rigid contact's is. Measured from the surface alone, the overlap was forgiven
        // every step and a contact pressed past
        // the soil's bearing capacity punched through the bedrock (a pad on 4 m of wet clay fell 70 m in 5 s).
        // Both are read at the lowest point along the hill, and the ways between them along its normal.
        let cells = Self::cells(&query);
        let surface = found.surface_height.value() - mean(cells.iter().map(|&c| lie.rise(middle(c) - low)));
        let floor = self.floor.unwrap_or(f64::INFINITY);
        let surface = surface.min(floor);
        let rock = bedrock(ground, &cells, (low, &lie)).min(surface);
        let left = low.y.min(surface) - rock;
        let (gap, stroke) = if left < 0.0 { (left * n.y, 0.0) } else { ((low.y - surface).max(0.0) * n.y, left * n.y) };
        let ahead = patch.centre + forward * (self.way * (0.5 * patch.length + 0.5 * CELL.value()));
        let onto = ground_ahead(ground, (ahead, right), Meters::new(self.width));
        let onto = onto.map(|a| Ahead { datum: a.datum.min(Meters::new(floor)), ..a });
        // Where the hill at the lowest point's height runs on to under the ground ahead.
        let under = low.y + mean(onto.iter().map(|a| lie.rise(middle(a.cell) - low)));
        let datum = if self.wheel {
            // A rolling wheel's depth is Bekker's sinkage under the ground its front arc meets, ahead of the rut it
            // presses. Read over its own rut, the datum is the rut's floor plus the depth the remembered pressure
            // reaches, and where the soil failed (the pressure capped at `q_u`) that falls short of the depth the
            // wheel reached: each time the patch came onto cells it had pressed, the depth was read too shallow, the
            // load too light, and the wheel sank on to bedrock (issue #111).
            mean(onto.iter().map(|a| a.datum.value() - lie.rise(middle(a.cell) - low)))
        } else {
            // A shoe's datum is read from the ground under it when it comes onto it and kept while it stays on the same
            // cells. Read afresh every step, it would carry the memory's rounding (up to 0.021 % of the pressure, the
            // remembered pressure never under the one applied) into the next step's depth each time the rut deepened,
            // and a shoe standing on one spot would stall short of its sinkage by a share that grows with depth.
            let on = match self.ground {
                Some((under, on)) if under == cells => on,
                _ => {
                    let datum = datum_of(ground, &found, &cells, self.contact_width(patch), (low, &lie));
                    DVec3::new(low.x, datum, low.z)
                }
            };
            self.ground = Some((cells, on));
            on.y + lie.rise(low - on)
        };
        let datum = datum.min(floor);
        self.datum = datum;
        let z = ((datum - low.y) * n.y).max(0.0);
        self.depth = z;
        self.beside = firm_beside(ground, &query).value() - lie.rise(patch.centre - low) - datum;
        let face = self.face(&found, patch);
        let (load, area) = carried_load(&found, &face, z);
        // Its blows are what the soil must carry: it holds its load at the depth where it bears them.
        let load = load / self.pounds;
        self.capacity = face.bears(z);
        // A rolling wheel on its floor deeper than its load presses the ground ahead rides up onto that ground (issue
        // #127): the support is asked to lift it by the climb, no further than the depth at which the soil carries the
        // load the wheel last put on it, and lifts it only while the soil carries more.
        // It gathers way upward by no more than the soil bears past its load, and by no more than its own weight again: asked for the whole
        // climb at once it would be thrown.
        let lift = (self.wheel && stroke > 0.0 && load > carried).then(|| {
            let needs = |d: f64| carried_load(&found, &face, d).0 / self.pounds;
            let dt = world.settings().step.value();
            let travel = self.travel(world, low, lie.heading()) * dt;
            let over = mean(onto.iter().map(|a| units_m(ground.solid_units(a.cell)))) - under;
            let least = z - settled(needs, carried, z);
            let up = climb(over * n.y, self.length, travel).min(least) / dt;
            let more = GRAVITY * dt * (load / carried.max(1.0) - 1.0).min(1.0);
            let slope = climb(over * n.y, self.length, UNIT.value()) / UNIT.value();
            (up.min(self.travel(world, at, n).max(0.0) + more), least / n.y, slope)
        });
        // What holds it across: the soil's own strength, or on a pan its hold on steel, over the share of its plate the soil has yielded under to
        // carry it: steel only lying in its old rut touches it at its crests, by the load over the pressure they yield at (Bowden & Tabor 1950).
        let touching = if self.pan && load > 0.0 { area * (carried / load).min(1.0) } else { area };
        let law = self.hold(ground, &found, low, touching);
        let strength = law.1 + carried * law.0;
        // The ground ahead is pressed from its own datum to the hill at the lowest point's depth: each point across the
        // contact to the hill over its own cell.
        let to = |cell: CellPos, _| Meters::new(low.y + lie.rise(middle(cell) - low));
        let width = Meters::new(self.width);
        let presses =
            |up: f64| compaction_ahead(ground, &onto, width, |cell, d| Meters::new(to(cell, d).value() + up)).value();
        // Climbing, it is held back by its load up the slope of its arc there and by what it still presses once it is up, where that is
        // less than pressing its way through: a drum before the hard steps of its own packed ramp pushed against a megapascal. So also while
        // it hops clear of its floor by a hair, as it does every other step on hard ground: held then by all it would press, it stood there.
        let climbs = lift.map_or(f64::INFINITY, |(_, least, slope)| presses(least) + carried * slope);
        let resist = presses(0.0).min(climbs) + snow_ahead(ground, onto.map(|a| a.cell), width).value();
        self.found = Some((found, patch));
        // The shear acts at the contact's lowest point, given as the same force through the axle and its lever's
        // moment, in world axes: the same row, which a wheel's spin does not turn, so a fast wheel's turn is not read
        // and splits no step (`tyres-tracks-rail.md` §4.2, K5).
        let ways = [(n, DVec3::ZERO), (lie.aside(), (low - at).cross(lie.aside())), (lie.heading(), DVec3::ZERO)];
        let hold = |cap: f64| ExternalKind::Bounded { cap: cap.max(0.0), slope: 0.0, rate: 0.0 };
        // The shear's cap is Mohr–Coulomb's on the support's force as the step is solved (#112); `strength`, on the
        // load it carried the step before, stands only where the two are not solved together, and on a pan, which the
        // soil holds by its adhesion first: its row need not wait for the support's.
        let drag = if self.pan { strength } else { 0.0 };
        let bears = match lift {
            Some((rate, ..)) if rate > 0.0 && gap <= UNIT.value() => ExternalKind::Resist { cap: load, rate },
            // A heel that slides along its furrow rides up so too: over its own length it comes onto ground that it has not pressed, and
            // rides up as much of the way to the depth its load needs as it slides of its length.
            _ if self.floor.is_some() && stroke > 0.0 && load > carried => {
                let up = z - settled(|d| carried_load(&found, &face, d).0, carried, z);
                let rate = up * self.travel(world, low, lie.heading()).abs() / self.length;
                ExternalKind::Resist { cap: load, rate }
            }
            _ => ExternalKind::Crush { gap, cap: load, stroke },
        };
        let friction = (!self.pan).then_some(law);
        Some(Holds { ways, at, kinds: [bears, hold(strength), hold(resist + drag)], friction })
    }

    /// What holds the contact along the ground: its friction coefficient on the soil and its cohesion's force over the
    /// `area` it stands on, N. The soil's own strength (Mohr-Coulomb), or under a pan its hold on steel.
    fn hold(&self, ground: &Ground, found: &PatchSample, low: DVec3, area: f64) -> (f64, f64) {
        let shear = &found.shear;
        if !self.pan {
            return (libm::tan(shear.friction.value()), area * shear.cohesion.value());
        }
        let cell = CellPos::under(Meters::new(low.x), Meters::new(low.z));
        let steel = ground.kind_at(cell, ground.solid_units(cell)).map(|kind| kind.params().steel_friction);
        // Where the soil shears more easily than it slips on the steel, a slurry, it shears.
        let friction = steel.map_or(shear.friction, |s| s.min(shear.friction));
        (libm::tan(friction.value()), area * shear.adhesion.value())
    }

    /// Says that it runs in a furrow that a lip ahead of it cut down to `floor` where it stands now ([`crate::Tine::floor`]), until told otherwise. The
    /// cells along a furrow's sides are cut over a part of them, and their one height stands over the furrow's floor.
    pub fn follow(&mut self, floor: Option<Meters>) {
        self.floor = floor.map(Meters::value).filter(|f| f.is_finite());
    }

    /// Lifts the contact clear of the ground for the coming step, as a plough body's heel is when its share leaves
    /// the land: its rows hold nothing and it leaves no rut, and where it comes down again it reads the ground afresh.
    /// False where the world refused a row.
    pub fn lift(&mut self, world: &mut World) -> bool {
        self.found = None;
        self.ground = None;
        self.depth = 0.0;
        let [support, sideways, along] = self.rows;
        let none = ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };
        world.set_external_row(support, ExternalKind::Crush { gap: IDLE, cap: 0.0, stroke: 0.0 })
            && world.set_external_row(sideways, none)
            && world.set_external_row(along, none)
    }

    /// The contact's face on `patch`.
    fn face(&self, found: &PatchSample, patch: Patch) -> Face {
        let radius = self.wheel.then_some(self.length);
        let on = founded(found, [self.width, patch.length].map(Meters::new));
        Face { radius, length: patch.length, width: self.width, beside: self.beside, on }
    }

    /// The width the soil's law is read at: the patch's lesser side on a shoe, the wheel's width on a wheel (Wong 2008,
    /// §4.1).
    fn contact_width(&self, patch: Patch) -> f64 {
        if self.wheel { self.width } else { patch.length.min(self.width) }
    }

    /// After the step: the rut the patch leaves on `ground` where the support carried a load, as the terrain's
    /// commits. Each cell remembers the virgin pressure at the depth reached through the law of the soil left at its
    /// floor ([`remembered`]), the law it is read back through.
    #[must_use]
    pub fn commits(&mut self, world: &World, ground: &Ground) -> Vec<Commit> {
        let (Some(force), Some([at, forward, right])) = (self.force(world), self.frame(world)) else {
            return Vec::new();
        };
        let low = self.lowest(at);
        let Some((found, patch)) = self.found.as_ref() else { return Vec::new() };
        // The soil under it yielded to the depth the contact reached, and carried the virgin pressure there: that is
        // what the ground remembers, not the step's mean force, which met the soil at the step's start and would
        // leave the memory a step's travel behind the rut. The depth is the rut's floor, as cut, under the datum:
        // measured to the contact itself, the fraction of a unit the floor is rounded up would be counted again every
        // step, and the memory would run ahead of the rut.
        let datum = self.datum;
        let floor = rut_floor(Meters::new(low.y)).value();
        let width = Meters::new(self.contact_width(*patch));
        // Read at the contact's lowest point: under a wheel's arc the soil there stands deepest beside its walls.
        let most = self.face(found, *patch).capacity(self.beside + datum - floor);
        let carried = |law: &Bekker, floor: f64| {
            let reached = Meters::new((datum - floor).max(0.0) * self.lie.normal().y);
            Pascals::new(law.pressure(width, reached).value().min(most).max(0.0))
        };
        let pressure = carried(&found.bekker.law, floor).value();
        let level = [patch.centre.x, low.y, patch.centre.z].map(Meters::new);
        let size = (Meters::new(patch.length), Meters::new(self.width));
        let blow = Newtons::new(force.value() * self.pounds);
        let mut rolled = if self.detail.is_full() {
            rolled_edits(ground, (level, forward.to_array(), right.to_array()), size, blow)
        } else {
            Vec::new()
        };
        self.owed += 1.0 / self.pounds;
        if self.owed >= 1.0 {
            self.owed -= 1.0;
        } else {
            rolled.retain(|edit| !matches!(edit, Edit::Knead { .. }));
        }
        // A pan is dragged: it shoves loose soil aside and never comes to stand on it. A dozer's belly, 1.7 m long, made firm
        // ground of a heap's foot up to 0.8 m over itself, and was stopped by it as by a bank (`docs/decisions.md` §663).
        if self.pan {
            rolled.retain(|edit| !matches!(edit, Edit::TreadIn { .. }));
        }
        let mut number = |edits: Vec<Edit>| {
            let commit = |edit| {
                self.sub = self.sub.wrapping_add(1);
                Commit { body: self.id, sub: self.sub, edit }
            };
            edits.into_iter().map(commit).collect::<Vec<_>>()
        };
        if force.value() <= 0.0 {
            return number(rolled);
        }
        let centre = DVec3::new(patch.centre.x, low.y + self.lie.rise(patch.centre - low), patch.centre.z);
        let commit = PatchCommit {
            owner: ContactOwner(u64::from(self.id)),
            sub_id: 0,
            centre: centre.to_array().map(Meters::new),
            forward: forward.to_array(),
            right: right.to_array(),
            length: Meters::new(patch.length),
            width: Meters::new(self.width),
            peak_pressure: Pascals::new(pressure),
            plastic_sinkage: Meters::new(0.0),
            slip_displacement: [Meters::new(0.0); 2],
            lateral_berm_bias: 0.0,
        };
        // A wheel cuts each cell to its rim over it, and each cell remembers the pressure at its own floor, through the
        // law of the soil left there.
        let normal = self.lie.normal().to_array();
        let edits = match (self.detail, self.wheel) {
            (TrackDetail::Simple, _) => one_rut_edit(&commit, low),
            (TrackDetail::Full, true) => {
                rim_rut_edits(&commit, (at - DVec3::Y * self.length, Meters::new(self.length)))
            }
            (TrackDetail::Full, false) => plane_rut_edits(&commit, normal),
        };
        let on = DVec3::new(low.x, datum, low.z);
        let mut edits = remembered_on(ground, edits, (on, normal), width, Pascals::new(most));
        // And what it bears down with, for the faces near it, and the loose soil and fill it rolls: both are the
        // ground's answer to a contact being there, which a simple track leaves out with the rest.
        if self.detail.is_full() {
            edits.extend(Edit::bears(
                patch.centre.to_array().map(Meters::new),
                force.value(),
                patch.length * self.width,
            ));
        }
        edits.extend(rolled);
        number(edits)
    }
}

/// The mean of `of`: none of nothing.
fn mean(of: impl Iterator<Item = f64>) -> f64 {
    let (sum, n) = of.fold((0.0, 0.0), |(s, n), v| (s + v, n + 1.0));
    if n > 0.0 { sum / n } else { 0.0 }
}
