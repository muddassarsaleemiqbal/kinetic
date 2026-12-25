//! Contacts of moving bodies' shapes with static surfaces (the upward faces of static boxes): found each tick, kept
//! from tick to tick by their body, shape and feature, each a three-row group (normal and two tangents) folded into
//! its body's diagonal block. A sticking corner holds an anchor on the surface, so it creeps only by its compliance;
//! a round feature (a wheel's rim, a sphere) holds its tangential velocity, so it rolls.

use core::cmp::Ordering;

use kn_geom::Shape;
use kn_math::{DQuat, DVec3, det};

use crate::body::{Body, Piece};

/// An upward face: its height, its extent in x and z, and its friction.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct Surface {
    pub top: f64,
    pub min: [f64; 2],
    pub max: [f64; 2],
    pub friction: f64,
}

/// What a contact does this tick.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub(crate) enum State {
    /// Not pressing: no rows.
    Off,
    /// Holding: normal and both tangents.
    Stick,
    /// Sliding: the normal row, and friction at the cone along `dir`.
    Slip,
}

/// A contact point.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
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
    /// Set once a contact turns `Off` (pulled) during this tick's active-set loop so redundant neighbors cannot 2-cycle.
    pub dropped: bool,
    /// Set once a contact switches `Stick -> Slip` during this tick so it cannot 2-cycle `Stick <-> Slip`.
    pub slipped: bool,
}

/// Whether no feature of `piece` can touch any surface this tick: its lowest possible point (its centre less the
/// farthest any feature lies from it) is above every surface by more than the margin and the most it can close in a
/// step (`h` times its body's speed plus spin times the farthest a feature lies from the body's centre). Only a
/// test that skips work: a piece it passes is searched as before, and one it skips could have made no contact.
fn out_of_reach((piece, at): (&Piece, DVec3), body: &Body, surfaces: &[Surface], margin: f64, h: f64) -> bool {
    let reach = piece.radius;
    let low = at.y - reach;
    let closing = h * (body.v.length() + body.w.length() * ((at - body.x).length() + reach));
    surfaces.iter().all(|s| {
        // Room for the rounding of the features' own sums, far above it.
        let slack = 1e-9 * (1.0 + low.abs() + s.top.abs() + closing + margin.abs());
        low - s.top > margin + closing + slack
    })
}

/// Whether no piece of `body` can touch any surface this tick: [`out_of_reach`] asked of its bounding sphere, against
/// the highest surface, `top` (and `far`, the farthest from zero). As it, only a test that skips work.
fn body_out_of_reach(body: &Body, (top, far): (f64, f64), margin: f64, h: f64) -> bool {
    let low = body.x.y - body.bound_radius;
    let closing = h * (body.v.length() + body.w.length() * body.bound_radius);
    low - top > margin + closing + 1e-9 * (1.0 + low.abs() + far + closing + margin.abs())
}

/// The lowest features of piece `p`, its centre `at`, world: (feature, point, round), stack-allocated (at most 8).
fn features(p: &Piece, at: DVec3, body: &Body) -> ([(usize, DVec3, bool); 8], usize) {
    let mut out = [(0, DVec3::ZERO, false); 8];
    let rot = body.q * p.rot;
    match p.shape {
        Shape::Box { half_extents: e } => {
            for (i, slot) in out.iter_mut().enumerate() {
                let s = |bit: usize| if i & bit == 0 { -1.0 } else { 1.0 };
                *slot = (i, at + rot * DVec3::new(s(1) * e.x, s(2) * e.y, s(4) * e.z), false);
            }
            (out, 8)
        }
        Shape::RoundBox { radius, .. } => {
            let e = p.shape.core();
            for (i, slot) in out.iter_mut().enumerate() {
                let s = |bit: usize| if i & bit == 0 { -1.0 } else { 1.0 };
                let corner = at + rot * DVec3::new(s(1) * e.x, s(2) * e.y, s(4) * e.z);
                *slot = (i, corner - DVec3::Y * radius.value(), false);
            }
            (out, 8)
        }
        // The trapezoid's eight corners, about the centre of mass the body is placed by.
        Shape::Wedge { half_extents: e, taper } => {
            let narrow = (e.x - taper.value()).max(0.0);
            let rise = p.shape.centroid_rise();
            for (i, slot) in out.iter_mut().enumerate() {
                let s = |bit: usize| if i & bit == 0 { -1.0 } else { 1.0 };
                let half = if s(2) > 0.0 { narrow } else { e.x };
                let corner = at + rot * DVec3::new(s(1) * half, s(2) * e.y - rise, s(4) * e.z);
                *slot = (i, corner, false);
            }
            (out, 8)
        }
        Shape::Sphere { radius } => {
            out[0] = (0, at - DVec3::Y * radius.value(), true);
            (out, 1)
        }
        Shape::Capsule { half_length, radius } => {
            let axis = rot * DVec3::X;
            out[0] = (0, at - axis * half_length.value() - DVec3::Y * radius.value(), true);
            out[1] = (1, at + axis * half_length.value() - DVec3::Y * radius.value(), true);
            (out, 2)
        }
        Shape::Cylinder { half_length, radius } => rims(at, rot, half_length.value(), radius.value()),
    }
}

/// A cylinder this near to upright stands on its end, by the height of its axis: within 10 degrees.
const STANDS: f64 = 0.985;

/// A cylinder's lowest rim points: one on each end's circle, or, standing, eight about its lower end's, fixed on it. A
/// ring's lowest point is at most `1 - cos 22.5°` = 8 % of its radius times its tilt above the rim's own. (It stood on
/// four only within a milliradian of upright: a crane's pad tipped past that went round and round its rim's one lowest
/// point, as a dropped coin does, and stamped 2 cm into the ground, decisions §1314.)
pub(crate) fn rims(at: DVec3, rot: DQuat, half: f64, r: f64) -> ([(usize, DVec3, bool); 8], usize) {
    let mut out = [(0, DVec3::ZERO, false); 8];
    let axis = rot * DVec3::X;
    if axis.y.abs() > STANDS {
        let e = usize::from(axis.y < 0.0);
        let c = at - axis * (half * axis.y.signum());
        let (u, v) = (rot * DVec3::Y * r, rot * DVec3::Z * r);
        let s = core::f64::consts::FRAC_1_SQRT_2;
        let ring = [u, (u + v) * s, v, (v - u) * s, -u, -(u + v) * s, -v, (u - v) * s];
        for (k, (slot, d)) in out.iter_mut().zip(ring).enumerate() {
            *slot = (2 + 8 * e + k, c + d, false);
        }
        return (out, 8);
    }
    let down = (-DVec3::Y + axis * axis.y).normalize() * r;
    out[0] = (0, at - axis * half + down, true);
    out[1] = (1, at + axis * half + down, true);
    (out, 2)
}

/// This tick's contacts: every feature within `margin` of a surface (plus how far it closes this tick), each kept
/// from `old` by its key with its anchor and state, written into `out`.
pub(crate) fn find_contacts(
    bodies: &[Body],
    group_of: &[Option<usize>],
    surfaces: &[Surface],
    margin: f64,
    h: f64,
    old: &[Contact],
    out: &mut Vec<Contact>,
) {
    out.clear();
    let mut next = 0;
    let highest = surfaces
        .iter()
        .fold((f64::NEG_INFINITY, 0.0_f64), |(top, far), s| (det::max(top, s.top), det::max(far, s.top.abs())));
    for (bi, body) in bodies.iter().enumerate() {
        if body.fixed || group_of.get(bi).copied().flatten().is_none() || body_out_of_reach(body, highest, margin, h) {
            continue;
        }
        for (pi, piece) in body.pieces.iter().enumerate() {
            let at = body.x + body.q * piece.at;
            // A lone piece's body was asked for already.
            if body.pieces.len() > 1 && out_of_reach((piece, at), body, surfaces, margin, h) {
                continue;
            }
            let (feats, nf) = features(piece, at, body);
            for &(fi, point, round) in feats.iter().take(nf) {
                let pv = body.point_velocity(point);
                let closing = -pv.y * h;
                for (si, s) in surfaces.iter().enumerate() {
                    let inside =
                        point.x >= s.min[0] && point.x <= s.max[0] && point.z >= s.min[1] && point.z <= s.max[1];
                    if !inside || point.y - s.top > margin + closing.max(0.0) {
                        continue;
                    }
                    // Both ticks' contacts are made in this order, so the last tick's are walked beside these.
                    let key = (bi, pi, fi, si);
                    let kept = loop {
                        let Some(c) = old.get(next) else { break None };
                        match (c.body, c.piece, c.feature, c.surface).cmp(&key) {
                            Ordering::Less => next += 1,
                            Ordering::Equal => break Some(c),
                            Ordering::Greater => break None,
                        }
                    };
                    let gap = point.y - s.top;
                    let start = |active: bool| {
                        let speed = if active { det::hypot(pv.x, pv.z) } else { 0.0 };
                        if !active {
                            (State::Off, DVec3::ZERO)
                        } else if speed > 0.02 {
                            (State::Slip, DVec3::new(-pv.x / speed, 0.0, -pv.z / speed))
                        } else {
                            (State::Stick, DVec3::ZERO)
                        }
                    };
                    let mut c = kept.copied().unwrap_or_else(|| {
                        let (state, dir) = start(gap - closing < 0.0);
                        Contact {
                            body: bi,
                            piece: pi,
                            feature: fi,
                            surface: si,
                            point,
                            round,
                            anchor: DVec3::new(point.x, s.top, point.z),
                            state,
                            friction: det::sqrt(piece.friction * s.friction),
                            impulse: [0.0; 3],
                            dir,
                            dropped: false,
                            slipped: false,
                        }
                    });
                    c.point = point;
                    c.round = round;
                    c.anchor.y = s.top;
                    c.dropped = false;
                    c.slipped = false;
                    if c.state == State::Off && ((gap - closing < 0.0 && closing > 1e-4 * h) || gap < -5e-4) {
                        let (state, dir) = start(true);
                        c.state = state;
                        if state == State::Slip {
                            c.dir = dir;
                        } else {
                            c.anchor = DVec3::new(point.x, s.top, point.z);
                        }
                    }
                    out.push(c);
                }
            }
        }
    }
}
