//! The reduced physical body, LOD1 (`person-body-balance.md` §5): one upright rigid body with the person's whole mass
//! and its inertia about the centre of mass, standing on the ground by contact, walked by a horizontal drive and held
//! upright by the balance's wrench.
//!
//! - **The body.** A capsule standing upright, its centre at the standing body's centre of mass (the layout's), its
//!   foot on the ground; its mass the build's and its inertia the fifteen segments' about their common centre of mass
//!   (each segment's own principal inertia turned into the world and moved by the parallel-axis theorem), so the
//!   whole mass `M` and `I_yy` match the full body's as §5 asks.
//! - **The balance's wrench.** A rotational spring and damper about the world's horizontal axes brings its tilt back to
//!   zero, standing in for the ankles' and hips' balance (their stiffness four times the toppling stiffness `M g h`
//!   and critically damped: estimates), and a damper slows its turn about the vertical. Each is what an implicit step of
//!   them on its own inertia gives, `(k (θ − h ω) − c ω) / (1 + h (c + h k) / I)`, put on it as a moment for the step: rows of
//!   the world's own said the same and had each such body solved as a machine is, forty times as dear as a loose
//!   body (decisions §1388).
//! - **The walk.** A horizontal force drives its velocity toward the walk's, `F = M (v* − v) / τ` with the social
//!   force's `τ = 0.5 s` (Helbing & Molnár 1995), no more than the boots' friction carries, `μ M g` with the dry
//!   floor's 0.7. The capsule itself slides without friction: the ground's grip on the feet is that force.

use kn_math::{DQuat, DVec3, det};
use kn_person_body::skeleton::SegmentBody;
use kn_person_body::{Build, Layout};
use kn_physics::{BodyDesc, BodyId, MassProperties, Pose, Shape, World};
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
    mass: f64,
    /// Its inertia about the world's axes, standing, kg·m².
    inertia: DVec3,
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
        let at = ground_point + DVec3::Y * height;
        let velocity = DVec3::new(velocity.x, 0.0, velocity.z);
        Self::upright(world, (mass, inertia), (height, 0.0), (at, velocity), group)
    }

    /// Puts someone of `layout` in `world` who stands on legs ([`crate::afar`]): `mass` with what they carry, its centre at `at` and moving at
    /// `velocity`.
    ///
    /// # Errors
    ///
    /// A body the world refuses.
    pub(crate) fn on_legs(
        world: &mut World,
        layout: &Layout,
        (mass, at, velocity): (kn_units::Kilograms, DVec3, DVec3),
        group: u32,
    ) -> Result<Self, SpawnError> {
        let (own, centre, inertia) = whole(layout);
        // What they carry is held close: it turns with them as so much more of them.
        let more = if own > 0.0 { mass.value() / own } else { 1.0 };
        let body = (mass.value(), inertia.map(|i| i * more));
        Self::upright(world, body, (centre.y, crate::afar::CLEAR), (at, velocity), group)
    }

    /// A body of that `mass` and inertia, upright, its centre `height` over the ground and its capsule ending `clear` over it.
    fn upright(
        world: &mut World,
        (mass, inertia): (f64, [f64; 3]),
        (height, clear): (f64, f64),
        (at, velocity): (DVec3, DVec3),
        group: u32,
    ) -> Result<Self, SpawnError> {
        let half = (height - clear - RADIUS).max(0.1);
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
        let desc = BodyDesc::dynamic(shape, SLIDING, Pose::new(at, upright)).with_mass(props);
        let body = world.add_body(&desc).map_err(|_| SpawnError::Body)?;
        world.set_push_out(body, Some(crate::soles::PUSHED));
        world.set_group(body, group);
        world.teleport(body, Pose::new(at, upright), velocity, DVec3::ZERO).map_err(|_| SpawnError::Body)?;
        Ok(Self { body, mass, inertia: DVec3::new(ix, iy, iz), height })
    }

    /// Drives the walk toward `velocity` (horizontal) for the next step of `world`, and holds it upright.
    pub fn walk(&self, world: &mut World, velocity: DVec3) {
        let (Some((v, _)), Some(pose)) = (world.velocity(self.body), world.pose(self.body)) else { return };
        let force = self.stride(v, velocity, GRIP * self.mass * kn_person_balance::lipm::G);
        self.hold_upright(world);
        world.apply_force(self.body, force, pose.position);
    }

    /// Its mass, with what they carry, kg.
    pub(crate) const fn mass(&self) -> f64 {
        self.mass
    }

    /// The walk's force on it, level, toward the velocity `want` from `v`, no more than `most`.
    pub(crate) fn stride(&self, v: DVec3, want: DVec3, most: f64) -> DVec3 {
        let force = (want - v).with_y(0.0) * (self.mass / TAU);
        let size = force.length();
        if size > most { force * (most / size) } else { force }
    }

    /// Holds it upright for the next step of `world`.
    pub(crate) fn hold_upright(&self, world: &mut World) {
        let (Some((_, spin)), Some(pose)) = (world.velocity(self.body), world.pose(self.body)) else { return };
        let moment = self.balance(pose.rotation, spin, world.settings().step.value());
        // The moment as a couple: two forces across an arm of a metre square to it.
        let arm = moment.any_orthogonal_vector().normalize_or(DVec3::X);
        let couple = moment.cross(arm);
        for (end, push) in [(0.5, couple), (-0.5, -couple)] {
            world.apply_force(self.body, push, pose.position + end * arm);
        }
    }

    /// The balance's moment on it over a step `h`, turned as `rotation` has it and turning at `spin`.
    fn balance(&self, rotation: DQuat, spin: DVec3, h: f64) -> DVec3 {
        let topple = STIFFER * self.mass * kn_person_balance::lipm::G * self.height;
        let up = rotation * DVec3::X;
        let across = up.cross(DVec3::Y);
        let back = across.normalize_or_zero() * det::atan2(across.length(), up.y);
        let about = |k: f64, c: f64, (back, spin, i): (f64, f64, f64)| {
            let asks = (k * (back - h * spin) - c * spin) / (1.0 + h * (c + h * k) / i);
            asks.clamp(-MOST_MOMENT, MOST_MOMENT)
        };
        let upright = |back: f64, spin: f64, i: f64| about(topple, 2.0 * det::sqrt(topple * i), (back, spin, i));
        DVec3::new(
            upright(back.x, spin.x, self.inertia.x),
            about(0.0, TURN_DAMPING, (0.0, spin.y, self.inertia.y)),
            upright(back.z, spin.z, self.inertia.z),
        )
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

    /// Takes the body out of `world`.
    pub fn remove(&self, world: &mut World) {
        world.remove_body(self.body);
    }
}
