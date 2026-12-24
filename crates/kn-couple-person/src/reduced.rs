//! The reduced physical body, LOD1 (`person-body-balance.md` §5): one upright rigid body with the person's whole mass
//! and its inertia about the centre of mass, standing on the ground by contact, walked by a horizontal drive and held
//! upright by the balance's wrench.
//!
//! - **The body.** A capsule standing upright, its centre at the standing body's centre of mass (the layout's), its
//!   foot on the ground; its mass the build's and its inertia the fifteen segments' about their common centre of mass
//!   (each segment's own principal inertia turned into the world and moved by the parallel-axis theorem), so the
//!   whole mass `M` and `I_yy` match the full body's as §5 asks.
//! - **The balance's wrench.** Two implicit rows hold its tilt about the world's horizontal axes to zero, a rotational
//!   spring and damper standing in for the ankles' and hips' balance (their stiffness four times the toppling
//!   stiffness `M g h` and critically damped: estimates); a third damps its turn about the vertical.
//! - **The walk.** A horizontal force drives its velocity toward the walk's, `F = M (v* − v) / τ` with the social
//!   force's `τ = 0.5 s` (Helbing & Molnár 1995), no more than the boots' friction carries, `μ M g` with the dry
//!   floor's 0.7. The capsule itself slides without friction: the ground's grip on the feet is that force.

use kn_math::{DQuat, DVec3, det};
use kn_person_body::skeleton::SegmentBody;
use kn_person_body::{Build, Layout};
use kn_physics::{BodyDesc, BodyId, ExternalKind, ExternalRowId, MassProperties, Pose, RowSide, Shape, World};
use kn_units::{CubicMeters, KilogramMetersSquared, Meters};

use crate::rig::{CLOTHED, SpawnError};

/// The capsule's surface: frictionless, the walk's force standing in for the feet's grip.
const SLIDING: kn_physics::Material = kn_physics::Material { friction: 0.0, ..CLOTHED };

/// The capsule's radius, m (estimate: about the shoulders' half width).
pub const RADIUS: f64 = 0.2;
/// The walk's relaxation time, s (Helbing & Molnár 1995's `τ`).
const TAU: f64 = 0.5;
/// The boots' friction on a dry floor, the most the walk's force may be over the weight (§2.4's 0.7).
const GRIP: f64 = 0.7;
/// The tilt rows' stiffness over the toppling stiffness `M g h` (estimate).
const STIFFER: f64 = 4.0;
/// The most the balance's wrench may be, N·m (estimate: about the ankles' and hips' strength together).
const MOST_MOMENT: f64 = 600.0;
/// The turn's damping, N·m·s/rad (estimate).
const TURN_DAMPING: f64 = 200.0;

/// The standing layout's whole mass, its centre of mass over the ground and its inertia about it, world axes
/// (facing +x): the full body's.
#[must_use]
pub fn whole(layout: &Layout) -> (f64, DVec3, [f64; 3]) {
    lumped(layout, |s| Some(Pose { position: s.centre, rotation: s.rotation }))
}

/// The segments' whole mass, their centre of mass and their inertia about it along the axes that `at` gives their poses in.
pub(crate) fn lumped(layout: &Layout, at: impl Fn(&SegmentBody) -> Option<Pose>) -> (f64, DVec3, [f64; 3]) {
    let placed = || layout.segments.iter().filter_map(|s| Some((s, at(s)?)));
    let mut m = 0.0;
    let mut c = DVec3::ZERO;
    for (s, pose) in placed() {
        m += s.mass.value();
        c += pose.position * s.mass.value();
    }
    let c = if m > 0.0 { c / m } else { DVec3::ZERO };
    let mut i = [0.0; 3];
    for (s, pose) in placed() {
        let r = kn_math::DMat3::from_quat(pose.rotation);
        let local = s.inertia.map(KilogramMetersSquared::value);
        let d = pose.position - c;
        let mass = s.mass.value();
        let parallel = [d.y * d.y + d.z * d.z, d.x * d.x + d.z * d.z, d.x * d.x + d.y * d.y];
        for (axis, (slot, p)) in i.iter_mut().zip(parallel).enumerate() {
            // The diagonal of R I Rᵀ: Σ_k R[axis][k]² I_k.
            let row = r.row(axis);
            *slot += row.x * row.x * local[0] + row.y * row.y * local[1] + row.z * row.z * local[2] + mass * p;
        }
    }
    (m, c, i)
}

/// A person at LOD1 in the world.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Reduced {
    /// The body.
    pub body: BodyId,
    rows: [ExternalRowId; 3],
    mass: f64,
    /// The centre of mass's height over the ground standing, m.
    pub height: f64,
}

impl Reduced {
    /// Puts a person of `build` in `world` at LOD1: the ground point under their centre of mass at `ground_point`,
    /// moving at `velocity` (horizontal), in collision group `group`.
    ///
    /// # Errors
    ///
    /// A body or row the world refuses.
    pub fn spawn(
        world: &mut World,
        build: Build,
        ground_point: DVec3,
        velocity: DVec3,
        group: u32,
    ) -> Result<Self, SpawnError> {
        let layout = Layout::standing(build);
        let (mass, centre, inertia) = whole(&layout);
        let height = centre.y;
        let half = (height - RADIUS).max(0.1);
        let shape = Shape::Capsule { half_length: Meters::new(half), radius: Meters::new(RADIUS) };
        // The capsule lies along its own x: stood up about z.
        let upright = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
        // Its inertia about its own axes: its x is the world's y.
        let [ix, iy, iz] = inertia;
        let props = MassProperties {
            mass: kn_units::Kilograms::new(mass),
            inertia: [iy, ix, iz].map(KilogramMetersSquared::new),
            volume: CubicMeters::new(shape.volume().value()),
        };
        let at = ground_point + DVec3::Y * height;
        let desc = BodyDesc::dynamic(shape, SLIDING, Pose::new(at, upright)).with_mass(props);
        let body = world.add_body(&desc).map_err(|_| SpawnError::Body)?;
        world.set_push_out(body, Some(crate::soles::PUSHED));
        world.set_group(body, group);
        let topple = STIFFER * mass * kn_person_balance::lipm::G * height;
        let mut rows = Vec::with_capacity(3);
        for (axis, i) in [(DVec3::X, ix), (DVec3::Z, iz)] {
            let damping = 2.0 * det::sqrt(topple * i);
            let kind = ExternalKind::Compliant {
                stiffness: topple,
                damping,
                position: 0.0,
                least: -MOST_MOMENT,
                most: MOST_MOMENT,
            };
            let side = RowSide::Body { body, force: DVec3::ZERO, point: at, moment: axis };
            rows.push(world.add_external_row(&[side], kind).map_err(|_| SpawnError::Joint)?);
        }
        let turn = ExternalKind::Compliant {
            stiffness: 0.0,
            damping: TURN_DAMPING,
            position: 0.0,
            least: -MOST_MOMENT,
            most: MOST_MOMENT,
        };
        let side = RowSide::Body { body, force: DVec3::ZERO, point: at, moment: DVec3::Y };
        rows.push(world.add_external_row(&[side], turn).map_err(|_| SpawnError::Joint)?);
        let rows: [ExternalRowId; 3] = rows.try_into().map_err(|_| SpawnError::Joint)?;
        let flat = DVec3::new(velocity.x, 0.0, velocity.z);
        world.teleport(body, Pose::new(at, upright), flat, DVec3::ZERO).map_err(|_| SpawnError::Body)?;
        Ok(Self { body, rows, mass, height })
    }

    /// Drives the walk toward `velocity` (horizontal) for the next step of `world`.
    pub fn walk(&self, world: &mut World, velocity: DVec3) {
        let Some((v, _)) = world.velocity(self.body) else { return };
        let Some(at) = world.pose(self.body).map(|p| p.position) else { return };
        let want = DVec3::new(velocity.x, 0.0, velocity.z);
        let mut force = (want - DVec3::new(v.x, 0.0, v.z)) * (self.mass / TAU);
        let most = GRIP * self.mass * kn_person_balance::lipm::G;
        let size = force.length();
        if size > most {
            force *= most / size;
        }
        world.apply_force(self.body, force, at);
    }

    /// The ground point under the centre of mass, `ground`'s height under it, and the horizontal velocity, world.
    #[must_use]
    pub fn state(&self, world: &World, ground: &impl kn_person_motion::gait::Ground) -> Option<(DVec3, DVec3)> {
        let p = world.pose(self.body)?.position;
        let (v, _) = world.velocity(self.body)?;
        Some((DVec3::new(p.x, ground.height(p.x, p.z), p.z), DVec3::new(v.x, 0.0, v.z)))
    }

    /// The body's tilt from upright, rad.
    #[must_use]
    pub fn tilt(&self, world: &World) -> f64 {
        world.pose(self.body).map_or(0.0, |p| {
            let up = p.rotation * DVec3::X;
            det::acos(up.y.clamp(-1.0, 1.0))
        })
    }

    /// Takes the body and its rows out of `world`.
    pub fn remove(&self, world: &mut World) {
        for r in self.rows {
            world.remove_external_row(r);
        }
        world.remove_body(self.body);
    }
}
