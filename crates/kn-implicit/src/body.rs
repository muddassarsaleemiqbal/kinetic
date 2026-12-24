//! A rigid body in maximal coordinates (a welded group of the model's bodies, merged), and the merging.

use kn_geom::Shape;
use kn_math::{DMat3, DQuat, DVec3, UnionFind};

use crate::model::{BodyDesc, Kind, Model};

/// One of a body's shapes, for contacts: the shape, its pose in the body's frame, bounding radius, friction and group.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct Piece {
    pub shape: Shape,
    pub at: DVec3,
    pub rot: DQuat,
    pub radius: f64,
    pub friction: f64,
    pub group: u32,
}

/// Bounding sphere radius of `shape` around its own centre, m.
pub(crate) fn shape_radius(shape: Shape) -> f64 {
    match shape {
        Shape::Box { half_extents } => half_extents.length(),
        Shape::RoundBox { radius, .. } => shape.core().length() + radius.value(),
        Shape::Sphere { radius } => radius.value(),
        Shape::Capsule { half_length, radius } => half_length.value() + radius.value(),
        Shape::Cylinder { half_length, radius } => kn_math::det::hypot(half_length.value(), radius.value()),
        // Its farthest corner is one of the wide face's, which its bounds about the centre of mass already hold.
        Shape::Wedge { .. } => shape.local_half_extents().length(),
    }
}

/// A rigid body.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct Body {
    pub mass: f64,
    /// Central inertia in the body's frame.
    pub inertia: DMat3,
    pub x: DVec3,
    pub q: DQuat,
    pub v: DVec3,
    pub w: DVec3,
    /// Velocity at the start of the last completed tick (for exact carrier acceleration in cargo load checks).
    pub prev_v: DVec3,
    pub prev_w: DVec3,
    pub fixed: bool,
    pub group: u32,
    pub pieces: Vec<Piece>,
    /// Precomputed bounding sphere radius about `x` covering every piece, m.
    pub bound_radius: f64,
    /// Tight local-frame AABB centre and half-extents covering every piece, m.
    pub local_center: DVec3,
    pub local_half: DVec3,
    /// Sleeping state for loose bodies.
    pub asleep: bool,
    pub still: f64,
    /// If merged as P5 cargo onto a carrier body, that carrier's body index.
    pub merged_into: Option<usize>,
    /// Merged P5 cargo mass, first moment `Σ m r` (body frame), and parallel-axis inertia about `x` (body frame).
    pub extra_mass: f64,
    pub extra_moment: DVec3,
    pub extra_inertia: DMat3,
    /// External force and torque about `x` (world, N and N·m) queued for the next step and cleared after it.
    pub ext_force: DVec3,
    pub ext_torque: DVec3,
}

/// How a body gives way to a row on it, found once a step however many rows are.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct Light {
    /// With what it carries, kg.
    pub mass: f64,
    pub inverse: InvInertia,
    /// Its share of the mass of all that its joints join it to.
    pub share: f64,
}

/// Compact representation of a body's inverse world inertia tensor so isotropic bodies (cubes, spheres) avoid full 3×3
/// matrix multiplies during contact preparation.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) enum InvInertia {
    Zero,
    Scalar(f64),
    Full(DMat3),
}

impl InvInertia {
    /// Applies the inverse world inertia tensor to angular impulse / Jacobian vector `v`.
    #[inline(always)]
    pub(crate) fn mul_vec(self, v: DVec3) -> DVec3 {
        match self {
            Self::Zero => DVec3::ZERO,
            Self::Scalar(s) => v * s,
            Self::Full(m) => m * v,
        }
    }
}

impl core::ops::Mul<DVec3> for InvInertia {
    type Output = DVec3;

    #[inline(always)]
    fn mul(self, rhs: DVec3) -> DVec3 {
        self.mul_vec(rhs)
    }
}

impl Body {
    /// Total mass including any merged cargo.
    pub(crate) fn total_mass(&self) -> f64 {
        self.mass + self.extra_mass
    }

    /// Its inertia (base + merged cargo) about `x` in world axes.
    pub(crate) fn world_inertia(&self) -> DMat3 {
        let r = DMat3::from_quat(self.q);
        r * (self.inertia + self.extra_inertia) * r.transpose()
    }

    /// First moment of merged cargo `Σ m r` in world axes.
    pub(crate) fn world_extra_moment(&self) -> DVec3 {
        self.q * self.extra_moment
    }

    /// Inverse world inertia (for loose-body pair contacts), preserving isotropic scalar form when exact.
    pub(crate) fn world_inv_inertia(&self) -> InvInertia {
        if self.fixed {
            return InvInertia::Zero;
        }
        if self.extra_inertia == DMat3::ZERO {
            let m = self.inertia;
            if m.x_axis.y == 0.0
                && m.x_axis.z == 0.0
                && m.y_axis.x == 0.0
                && m.y_axis.z == 0.0
                && m.z_axis.x == 0.0
                && m.z_axis.y == 0.0
            {
                let (ix, iy, iz) = (m.x_axis.x, m.y_axis.y, m.z_axis.z);
                if ix <= 0.0 || iy <= 0.0 || iz <= 0.0 {
                    return InvInertia::Zero;
                }
                if ix == iy && iy == iz {
                    return InvInertia::Scalar(1.0 / ix);
                }
                let r = DMat3::from_quat(self.q);
                let inv = DMat3::from_diagonal(DVec3::new(1.0 / ix, 1.0 / iy, 1.0 / iz));
                return InvInertia::Full(r * inv * r.transpose());
            }
        }
        let iw = self.world_inertia();
        if iw.determinant().abs() > 0.0 { InvInertia::Full(iw.inverse()) } else { InvInertia::Zero }
    }

    /// Furthest distance from `x` to any corner/point of its shapes, m.
    pub(crate) const fn reach(&self) -> f64 {
        self.bound_radius
    }

    /// The velocity of the point at world position `p` moving with it.
    pub(crate) fn point_velocity(&self, p: DVec3) -> DVec3 {
        self.v + self.w.cross(p - self.x)
    }
}

/// Where a model body lives: its group and its pose in the group's frame.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct Member {
    pub group: usize,
    pub at: DVec3,
    pub rot: DQuat,
}

/// Merges the model's bodies joined by fixed joints into groups: their mass, centre of mass and inertia by the
/// parallel-axis theorem, the group's frame at the centre of mass with world axes, its momentum kept.
pub(crate) fn merge(model: &Model) -> (Vec<Body>, Vec<Member>) {
    let n = model.bodies.len();
    let mut sets = UnionFind::new(n);
    for j in &model.joints {
        if j.kind == Kind::Fixed && j.parent < n && j.child < n {
            sets.join(j.parent, j.child);
        }
    }
    let mut root_group: Vec<Option<usize>> = vec![None; n];
    let mut members_of: Vec<Vec<usize>> = Vec::new();
    for i in 0..n {
        let r = sets.find(i);
        let g = if let Some(g) = root_group.get(r).copied().flatten() {
            g
        } else {
            members_of.push(Vec::new());
            let g = members_of.len() - 1;
            if let Some(slot) = root_group.get_mut(r) {
                *slot = Some(g);
            }
            g
        };
        if let Some(m) = members_of.get_mut(g) {
            m.push(i);
        }
    }
    let mut members = vec![Member { group: 0, at: DVec3::ZERO, rot: DQuat::IDENTITY }; n];
    let bodies = members_of
        .iter()
        .enumerate()
        .map(|(g, list)| {
            let descs: Vec<(usize, &BodyDesc)> =
                list.iter().filter_map(|&i| model.bodies.get(i).map(|d| (i, d))).collect();
            let body = combine(&descs);
            for &(i, d) in &descs {
                if let Some(m) = members.get_mut(i) {
                    *m = Member { group: g, at: d.position - body.x, rot: d.rotation };
                }
            }
            body
        })
        .collect();
    (bodies, members)
}

/// One body from its members.
pub(crate) fn combine(descs: &[(usize, &BodyDesc)]) -> Body {
    let fixed = descs.iter().any(|(_, d)| d.fixed);
    let mass: f64 = descs.iter().map(|(_, d)| d.mass).sum();
    let x = if mass > 0.0 {
        descs.iter().map(|(_, d)| d.position * d.mass).sum::<DVec3>() / mass
    } else {
        descs.first().map_or(DVec3::ZERO, |(_, d)| d.position)
    };
    let mut inertia = DMat3::ZERO;
    let mut momentum = DVec3::ZERO;
    let mut angular = DVec3::ZERO;
    for (_, d) in descs {
        let r = DMat3::from_quat(d.rotation);
        let own = r * DMat3::from_diagonal(d.inertia) * r.transpose();
        let o = d.position - x;
        let shift = DMat3::from_diagonal(DVec3::splat(o.length_squared())) - outer(o, o);
        inertia += own + shift * d.mass;
        momentum += d.velocity * d.mass;
        angular += own * d.angular_velocity + o.cross(d.velocity * d.mass);
    }
    let inv_inertia = if inertia.determinant().abs() > 0.0 { inertia.inverse() } else { DMat3::ZERO };
    let v = if mass > 0.0 { momentum / mass } else { DVec3::ZERO };
    let w = inv_inertia * angular;
    let pieces: Vec<Piece> = descs
        .iter()
        .filter(|(_, d)| d.collides)
        .map(|(_, d)| Piece {
            shape: d.shape,
            at: d.position - x,
            rot: d.rotation,
            radius: shape_radius(d.shape),
            friction: d.friction,
            group: d.group,
        })
        .collect();
    let bound_radius = pieces.iter().fold(0.0_f64, |r, p| kn_math::det::max(r, p.at.length() + p.radius));
    let (local_center, local_half) = local_aabb(&pieces);
    let group = descs.iter().map(|(_, d)| d.group).find(|&g| g != 0).unwrap_or(0);
    let (v, w) = if fixed { (DVec3::ZERO, DVec3::ZERO) } else { (v, w) };
    Body {
        mass,
        inertia,
        x,
        q: DQuat::IDENTITY,
        v,
        w,
        prev_v: v,
        prev_w: w,
        fixed,
        group,
        pieces,
        bound_radius,
        local_center,
        local_half,
        asleep: false,
        still: 0.0,
        merged_into: None,
        extra_mass: 0.0,
        extra_moment: DVec3::ZERO,
        extra_inertia: DMat3::ZERO,
        ext_force: DVec3::ZERO,
        ext_torque: DVec3::ZERO,
    }
}

impl Body {
    /// Gives a body of one piece another shape, its centre at `at` in the body's frame. `false` for one of more or none.
    pub(crate) fn reshape(&mut self, shape: Shape, at: DVec3) -> bool {
        let [piece] = self.pieces.as_mut_slice() else { return false };
        (piece.shape, piece.at, piece.radius) = (shape, at, shape_radius(shape));
        self.bound_radius = at.length() + piece.radius;
        (self.local_center, self.local_half) = local_aabb(&self.pieces);
        true
    }
}

/// Tight local-frame AABB `(center, half_extents)` enclosing `pieces`.
fn local_aabb(pieces: &[Piece]) -> (DVec3, DVec3) {
    if pieces.is_empty() {
        return (DVec3::ZERO, DVec3::ZERO);
    }
    let (mut lo, mut hi) = (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY));
    for p in pieces {
        let r = DMat3::from_quat(p.rot);
        let h = match p.shape {
            Shape::Box { half_extents } | Shape::RoundBox { half_extents, .. } => half_extents,
            Shape::Sphere { radius } => DVec3::splat(radius.value()),
            Shape::Capsule { half_length, radius } => {
                DVec3::new(half_length.value() + radius.value(), radius.value(), radius.value())
            }
            Shape::Cylinder { half_length, radius } => DVec3::new(half_length.value(), radius.value(), radius.value()),
            Shape::Wedge { .. } => p.shape.local_half_extents(),
        };
        let ext = DVec3::new(
            r.x_axis.x.abs() * h.x + r.y_axis.x.abs() * h.y + r.z_axis.x.abs() * h.z,
            r.x_axis.y.abs() * h.x + r.y_axis.y.abs() * h.y + r.z_axis.y.abs() * h.z,
            r.x_axis.z.abs() * h.x + r.y_axis.z.abs() * h.y + r.z_axis.z.abs() * h.z,
        );
        lo = lo.min(p.at - ext);
        hi = hi.max(p.at + ext);
    }
    ((lo + hi) * 0.5, (hi - lo) * 0.5)
}

/// `a bᵀ`.
pub(crate) fn outer(a: DVec3, b: DVec3) -> DMat3 {
    DMat3::from_cols(a * b.x, a * b.y, a * b.z)
}
