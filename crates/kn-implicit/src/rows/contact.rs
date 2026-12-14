//! Contacts of moving bodies' shapes with static surfaces (the upward faces of static boxes): found each tick, kept
//! from tick to tick by their body, shape and feature, each a three-row group (normal and two tangents) folded into
//! its body's diagonal block. A sticking corner holds an anchor on the surface, so it creeps only by its compliance;
//! a round feature (a wheel's rim, a sphere) holds its tangential velocity, so it rolls.

use kn_geom::Shape;
use kn_math::DVec3;

use crate::body::{Body, Piece};

/// An upward face: its height, its extent in x and z, and its friction.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Surface {
    pub top: f64,
    pub min: [f64; 2],
    pub max: [f64; 2],
    pub friction: f64,
}

/// What a contact does this tick.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum State {
    /// Not pressing: no rows.
    Off,
    /// Holding: normal and both tangents.
    Stick,
    /// Sliding: the normal row, and friction at the cone along `dir`.
    Slip,
}

/// A contact point.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Contact {
    pub body: usize,
    pub piece: usize,
    pub feature: usize,
    pub surface: usize,
    /// The point, world, this tick.
    pub point: DVec3,
    /// Whether the feature rolls (no anchor).
    pub round: bool,
    /// The anchor on the surface a sticking corner holds.
    pub anchor: DVec3,
    pub state: State,
    pub friction: f64,
    /// The last solve's impulse: normal, then along x and z.
    pub impulse: [f64; 3],
    /// The friction's direction while sliding (a unit tangent, the way the impulse acts).
    pub dir: DVec3,
}

impl Contact {
    /// Its three rows' Jacobians on its body (normal, x, z) and violations.
    pub(crate) fn rows(&self, body: &Body) -> [([f64; 6], f64); 3] {
        let r = self.point - body.x;
        let row = |t: DVec3| {
            let a = r.cross(t);
            [t.x, t.y, t.z, a.x, a.y, a.z]
        };
        let (gx, gz) =
            if self.round { (0.0, 0.0) } else { (self.point.x - self.anchor.x, self.point.z - self.anchor.z) };
        [(row(DVec3::Y), self.point.y - self.anchor.y), (row(DVec3::X), gx), (row(DVec3::Z), gz)]
    }
}

/// Whether no feature of `piece` can touch any surface this tick: its lowest possible point (its centre less the
/// farthest any feature lies from it) is above every surface by more than the margin and the most it can close in a
/// step (`h` times its body's speed plus spin times the farthest a feature lies from the body's centre). Only a
/// test that skips work: a piece it passes is searched as before, and one it skips could have made no contact.
fn out_of_reach(piece: &Piece, body: &Body, surfaces: &[Surface], margin: f64, h: f64) -> bool {
    let at = body.x + body.q * piece.at;
    let reach = match piece.shape {
        Shape::Box { half_extents } => half_extents.length(),
        Shape::Sphere { radius } => radius.value(),
        Shape::Capsule { half_length, radius } => half_length.value() + radius.value(),
        Shape::Cylinder { half_length, radius } => kn_math::det::hypot(half_length.value(), radius.value()),
    };
    let low = at.y - reach;
    let closing = h * (body.v.length() + body.w.length() * ((at - body.x).length() + reach));
    surfaces.iter().all(|s| {
        // Room for the rounding of the features' own sums, far above it.
        let slack = 1e-9 * (1.0 + low.abs() + s.top.abs() + closing + margin.abs());
        low - s.top > margin + closing + slack
    })
}

/// A shape's lowest features, world: (feature, point, round).
fn features(p: &Piece, body: &Body) -> Vec<(usize, DVec3, bool)> {
    let at = body.x + body.q * p.at;
    let rot = body.q * p.rot;
    match p.shape {
        Shape::Box { half_extents: e } => (0..8_usize)
            .map(|i| {
                let s = |bit: usize| if i & bit == 0 { -1.0 } else { 1.0 };
                (i, at + rot * DVec3::new(s(1) * e.x, s(2) * e.y, s(4) * e.z), false)
            })
            .collect(),
        Shape::Sphere { radius } => vec![(0, at - DVec3::Y * radius.value(), true)],
        Shape::Capsule { half_length, radius } => {
            let axis = rot * DVec3::X;
            [-1.0, 1.0]
                .into_iter()
                .enumerate()
                .map(|(i, s)| (i, at + axis * (s * half_length.value()) - DVec3::Y * radius.value(), true))
                .collect()
        }
        Shape::Cylinder { half_length, radius } => rims(at, rot * DVec3::X, half_length.value(), radius.value()),
    }
}

/// A cylinder's lowest rim points: one on each end's circle, or four on each when it stands upright.
fn rims(at: DVec3, axis: DVec3, half: f64, r: f64) -> Vec<(usize, DVec3, bool)> {
    let down = -DVec3::Y + axis * axis.y;
    let mut out = Vec::new();
    for (e, s) in [-1.0, 1.0].into_iter().enumerate() {
        let c = at + axis * (s * half);
        if down.length() > 1e-3 {
            out.push((e, c + down.normalize() * r, true));
        } else {
            let u = axis.any_orthonormal_vector();
            let v = axis.cross(u);
            for (k, d) in [u, v, -u, -v].into_iter().enumerate() {
                out.push((2 + 4 * e + k, c + d * r, false));
            }
        }
    }
    out
}

/// This tick's contacts: every feature within `margin` of a surface (plus how far it closes this tick), each kept
/// from `old` by its key with its anchor and state.
pub(crate) fn find_contacts(
    bodies: &[Body],
    surfaces: &[Surface],
    margin: f64,
    h: f64,
    old: &[Contact],
) -> Vec<Contact> {
    let mut out = Vec::new();
    for (bi, body) in bodies.iter().enumerate().filter(|(_, b)| !b.fixed) {
        for (pi, piece) in body.pieces.iter().enumerate() {
            if out_of_reach(piece, body, surfaces, margin, h) {
                continue;
            }
            for (fi, point, round) in features(piece, body) {
                let closing = -body.point_velocity(point).y * h;
                for (si, s) in surfaces.iter().enumerate() {
                    let inside =
                        point.x >= s.min[0] && point.x <= s.max[0] && point.z >= s.min[1] && point.z <= s.max[1];
                    if !inside || point.y - s.top > margin + closing.max(0.0) {
                        continue;
                    }
                    // The contacts are made in this order, so the last tick's are sorted by these keys.
                    let kept = old
                        .binary_search_by(|c| (c.body, c.piece, c.feature, c.surface).cmp(&(bi, pi, fi, si)))
                        .ok()
                        .and_then(|k| old.get(k));
                    let gap = point.y - s.top;
                    let friction = kn_math::det::sqrt(piece.friction * s.friction);
                    let mut c = kept.copied().unwrap_or(Contact {
                        body: bi,
                        piece: pi,
                        feature: fi,
                        surface: si,
                        point,
                        round,
                        anchor: DVec3::new(point.x, s.top, point.z),
                        state: if gap - closing < 0.0 { State::Stick } else { State::Off },
                        friction,
                        impulse: [0.0; 3],
                        dir: DVec3::ZERO,
                    });
                    c.point = point;
                    c.round = round;
                    c.anchor.y = s.top;
                    if c.state == State::Off && gap - closing < 0.0 {
                        c.state = State::Stick;
                        c.anchor = DVec3::new(point.x, s.top, point.z);
                    }
                    out.push(c);
                }
            }
        }
    }
    out
}
