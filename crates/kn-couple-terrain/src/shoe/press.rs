//! A shoe pressing the ground (`terrain.md` §5, §6.2 item 2; `docs/decisions.md` §142).
//!
//! Each step the shoe asks the ground what lies under its patch ([`kn_terrain::sample`]) and stands on it through
//! two rows:
//! - **Support**, vertical through the shoe's centre: a crush row ([`ExternalKind::Crush`]) whose gap is the patch's
//!   height over the sampled surface and whose cap is `A · min(p_virgin(s_eq + δ), q_u)`. `s_eq` is the depth at which
//!   Bekker's virgin curve reaches the pressure the ground remembers carrying ([`kn_terrain_world::World::
//!   preconsolidation`]), `δ` the shoe's depth below the bank (loose soil over it yields at the remembered pressure,
//!   no stiffer than the ground under it, and is pressed out to the berms), and `q_u` the ground's bearing capacity under a
//!   footing of the patch's size (Bekker, *Introduction to Terrain-Vehicle Systems*, 1969; Wong, *Theory of Ground
//!   Vehicles*, 4th ed., 2008, §2.2, §2.4). The soil yields at that pressure and holds any lighter load still; it
//!   pushes nothing back out, so unloading is rigid (no rebound: no soil has a cited unloading stiffness yet, issue
//!   #109, so the plastic limit `k_u → ∞` of Wong's unloading line is taken). Its stroke is the soil left over
//!   bedrock, where it stops dead. One row through the centre carries no moment: a body stands on several shoes.
//! - **Shear**, level across the shoe: holds its sideways slip at zero up to the soil's Mohr–Coulomb strength over
//!   the patch, `A c + N tan φ` (Coulomb 1776; Wong 2008, §2.5), `N` the support's force the step before.
//!
//! After the step, where the support carried a load, the shoe commits its patch: the rut is pressed to the shoe's
//! height and its soil pushed to the berms ([`kn_terrain::rut_edits`]), and the ground remembers the virgin pressure
//! at the depth the shoe reached (capped by `q_u`). That depth is the rut's floor under the ground's virgin datum,
//! the bank's height plus `s_eq` when the shoe came onto that ground, kept while it stays on the same cells. So the
//! sinkage lives in the ground, not in the shoe: the next wheel in the rut finds the rut floor as the surface and the
//! remembered pressure as `s_eq`, and a load no greater than the one that made the rut sinks no further (Holm 1969,
//! multi-pass). Along the track the shoe rolls: its drive, and the motion resistance of the rut it
//! presses, come from the body that carries it.

use kn_math::DVec3;
use kn_physics::{BodyId, ExternalKind, ExternalRowId, JointError, RowSide, World};
use kn_terrain::{Commit, rut_edits, rut_floor, sample};
use kn_terrain_contact::{ContactOwner, MAX_SAMPLES, PatchCommit, PatchQuery, PatchSample};
use kn_terrain_world::{CellPos, World as Ground};
use kn_units::{Meters, Newtons, Pascals};

/// A support row's gap when it has nothing under it: far past any step's motion.
const IDLE: f64 = 1e6;

/// A shoe on a body.
#[derive(Clone, Debug, PartialEq)]
pub struct Shoe {
    id: u32,
    body: BodyId,
    /// The patch's centre in the body's frame; the patch is level in the body's `x`–`z` plane.
    local: DVec3,
    /// Along the body's `x`, across its `z`.
    length: f64,
    width: f64,
    /// Support, then shear.
    rows: [ExternalRowId; 2],
    /// What the ground answered for the coming step.
    found: Option<PatchSample>,
    /// The ground the patch stands on, its sample points' cells, and the height of that ground's virgin datum: the
    /// level its surface stood at before any of the sinkage the ground remembers, the bank's height plus `s_eq` when the
    /// shoe came onto it. See [`Shoe::prepare`].
    ground: Option<([CellPos; MAX_SAMPLES], f64)>,
    sub: u32,
}

impl Shoe {
    /// A shoe on `body`, numbered `id` in the terrain's commits: its patch centred at `local` in the body's frame,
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
        let [length, width] = size.map(Meters::value);
        if !(length > 0.0 && width > 0.0 && local.is_finite()) {
            return Err(JointError::BadExternalRow);
        }
        let pose = world.pose(body).ok_or(JointError::NoSuchBody)?;
        let point = pose.transform_point(local);
        let up = RowSide::Body { body, force: DVec3::Y, point, moment: DVec3::ZERO };
        let across = RowSide::Body { body, force: level(pose.rotation * DVec3::Z), point, moment: DVec3::ZERO };
        let support = world.add_external_row(&[up], ExternalKind::Crush { gap: IDLE, cap: 0.0, stroke: 0.0 })?;
        let shear = world.add_external_row(&[across], ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 })?;
        Ok(Self { id, body, local, length, width, rows: [support, shear], found: None, ground: None, sub: 0 })
    }

    /// Its number in the terrain's commits.
    #[must_use]
    pub const fn id(&self) -> u32 {
        self.id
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

    /// What the ground answered for this step.
    #[must_use]
    pub const fn found(&self) -> Option<&PatchSample> {
        self.found.as_ref()
    }

    fn area(&self) -> f64 {
        self.length * self.width
    }

    /// The patch's centre, heading and lateral axis now (world), level.
    fn frame(&self, world: &World) -> Option<[DVec3; 3]> {
        let pose = world.pose(self.body)?;
        let point = pose.transform_point(self.local);
        Some([point, level(pose.rotation * DVec3::X), level(pose.rotation * DVec3::Z)])
    }

    /// The query for the patch at `frame`: sixteen points on a 4 × 4 grid at the centres of its quarters.
    fn query(&self, [centre, forward, right]: [DVec3; 3]) -> PatchQuery {
        let mut sample_offsets = [(Meters::new(0.0), Meters::new(0.0)); MAX_SAMPLES];
        let quarters = [-0.375, -0.125, 0.125, 0.375];
        let grid = quarters.iter().flat_map(|&f| quarters.iter().map(move |&r| (f, r)));
        for (o, (f, r)) in sample_offsets.iter_mut().zip(grid) {
            *o = (Meters::new(f * self.length), Meters::new(r * self.width));
        }
        PatchQuery {
            owner: ContactOwner(u64::from(self.id)),
            sub_id: 0,
            centre: centre.to_array().map(Meters::new),
            forward: forward.to_array(),
            right: right.to_array(),
            length: Meters::new(self.length),
            width: Meters::new(self.width),
            grouser_height: Meters::new(0.0),
            sample_offsets,
            sample_count: u8::try_from(MAX_SAMPLES).unwrap_or(u8::MAX),
        }
    }

    /// The cells under the query's sample points.
    fn cells(&self, q: &PatchQuery) -> [CellPos; MAX_SAMPLES] {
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
    pub fn prepare(&mut self, world: &mut World, ground: &Ground) -> bool {
        let carried = self.force(world).map_or(0.0, |f| f.value().max(0.0));
        let Some(frame) = self.frame(world) else { return false };
        let [centre, _, right] = frame;
        let query = self.query(frame);
        let found = sample(ground, &query);
        // Under the surface the shoe has pressed in (the rut's floor is rounded up to a whole unit over it): the soil
        // yielded to where it stands and pushes nothing back out, so it meets the shoe there, not at the surface.
        let gap = (centre.y - found.surface_height.value()).max(0.0);
        let narrow = Meters::new(self.length.min(self.width));
        // The datum is read from the ground when the shoe comes onto it and kept while it stays on the same cells. Read
        // afresh every step, it would carry the memory's rounding (up to 0.021 % of the pressure, the remembered
        // pressure never under the one applied) into the next step's depth each time the rut deepened, and a shoe
        // standing on one spot would stall short of its sinkage by a share that grows with depth.
        let cells = self.cells(&query);
        let datum = match self.ground {
            Some((under, datum)) if under == cells => datum,
            _ => bank(&found) + found.bekker.deepest.value(),
        };
        self.ground = Some((cells, datum));
        let sunk = Meters::new((datum - centre.y).max(0.0));
        let virgin = found.bekker.law.pressure(narrow, sunk).value();
        let cap = self.area() * virgin.min(found.bearing.ultimate.value()).max(0.0);
        let stroke = found.bedrock_clearance.value().max(0.0);
        let shear = &found.shear;
        let strength = self.area() * shear.cohesion.value() + carried * libm::tan(shear.friction.value());
        let across = RowSide::Body { body: self.body, force: right, point: centre, moment: DVec3::ZERO };
        let up = RowSide::Body { body: self.body, force: DVec3::Y, point: centre, moment: DVec3::ZERO };
        self.found = Some(found);
        let [support, sideways] = self.rows;
        let moved = world.set_external_row_sides(support, &[up]) && world.set_external_row_sides(sideways, &[across]);
        moved
            && world.set_external_row(support, ExternalKind::Crush { gap, cap, stroke })
            && world.set_external_row(sideways, ExternalKind::Bounded { cap: strength.max(0.0), slope: 0.0, rate: 0.0 })
    }

    /// After the step: the rut the patch leaves where the support carried a load, as the terrain's commits.
    #[must_use]
    pub fn commits(&mut self, world: &World) -> Vec<Commit> {
        let (Some(force), Some([centre, forward, right])) = (self.force(world), self.frame(world)) else {
            return Vec::new();
        };
        let Some(found) = self.found.as_ref().filter(|_| force.value() > 0.0) else { return Vec::new() };
        // The soil under it yielded to the depth the shoe reached, and carried the virgin pressure there: that is
        // what the ground remembers, not the step's mean force, which met the soil at the step's start and would
        // leave the memory a step's travel behind the rut. The depth is the rut's floor, as cut, under the datum:
        // measured to the shoe itself, the fraction of a unit the floor is rounded up would be counted again every
        // step, and the memory would run ahead of the rut.
        let Some((_, datum)) = self.ground else { return Vec::new() };
        let floor = rut_floor(Meters::new(centre.y)).value();
        let reached = Meters::new((datum - floor).max(0.0));
        let virgin = found.bekker.law.pressure(Meters::new(self.length.min(self.width)), reached).value();
        let pressure = virgin.min(found.bearing.ultimate.value()).max(0.0);
        let commit = PatchCommit {
            owner: ContactOwner(u64::from(self.id)),
            sub_id: 0,
            centre: centre.to_array().map(Meters::new),
            forward: forward.to_array(),
            right: right.to_array(),
            length: Meters::new(self.length),
            width: Meters::new(self.width),
            peak_pressure: Pascals::new(pressure),
            plastic_sinkage: Meters::new(0.0),
            slip_displacement: [Meters::new(0.0); 2],
            lateral_berm_bias: 0.0,
        };
        rut_edits(&commit)
            .into_iter()
            .map(|edit| {
                self.sub = self.sub.wrapping_add(1);
                Commit { body: self.id, sub: self.sub, edit }
            })
            .collect()
    }
}

/// The mean height of the bank under the patch's points: the surface less the loose soil on it.
fn bank(found: &PatchSample) -> f64 {
    let loose: f64 = found.point_loose.iter().map(|l| l.value()).sum();
    found.surface_height.value() - loose / f64::from(u32::try_from(MAX_SAMPLES).unwrap_or(1))
}

/// A direction along the ground, level and of unit length.
fn level(v: DVec3) -> DVec3 {
    DVec3::new(v.x, 0.0, v.z).normalize_or_zero()
}
