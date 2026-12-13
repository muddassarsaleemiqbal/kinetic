//! A rigid body in maximal coordinates (a welded group of the model's bodies, merged), and the merging.

use kn_geom::Shape;
use kn_math::{DMat3, DQuat, DVec3, UnionFind};

use crate::model::{BodyDesc, Kind, Model};

/// One of a body's shapes, for contacts: the shape, its pose in the body's frame and its friction.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Piece {
    pub shape: Shape,
    pub at: DVec3,
    pub rot: DQuat,
    pub friction: f64,
}

/// A rigid body.
#[derive(Clone, Debug)]
pub(crate) struct Body {
    pub mass: f64,
    /// Central inertia in the body's frame.
    pub inertia: DMat3,
    pub x: DVec3,
    pub q: DQuat,
    pub v: DVec3,
    pub w: DVec3,
    pub fixed: bool,
    pub pieces: Vec<Piece>,
}

impl Body {
    /// Its central inertia in world axes.
    pub(crate) fn world_inertia(&self) -> DMat3 {
        let r = DMat3::from_quat(self.q);
        r * self.inertia * r.transpose()
    }

    /// The velocity of the point at world position `p` moving with it.
    pub(crate) fn point_velocity(&self, p: DVec3) -> DVec3 {
        self.v + self.w.cross(p - self.x)
    }
}

/// Where a model body lives: its group and its pose in the group's frame.
#[derive(Clone, Copy, Debug)]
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
fn combine(descs: &[(usize, &BodyDesc)]) -> Body {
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
    let pieces = descs
        .iter()
        .filter(|(_, d)| d.collides)
        .map(|(_, d)| Piece { shape: d.shape, at: d.position - x, rot: d.rotation, friction: d.friction })
        .collect();
    let (v, w) = if fixed { (DVec3::ZERO, DVec3::ZERO) } else { (v, w) };
    Body { mass, inertia, x, q: DQuat::IDENTITY, v, w, fixed, pieces }
}

/// `a bᵀ`.
pub(crate) fn outer(a: DVec3, b: DVec3) -> DMat3 {
    DMat3::from_cols(a * b.x, a * b.y, a * b.z)
}
