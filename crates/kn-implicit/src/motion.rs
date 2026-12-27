//! How a body moves over a step at a steady speed, and how far a point it carries is from going straight.
//!
//! A part on an axle goes round it once with every turn, and the axle goes where what carries it goes. Its spin is taken
//! about its own axle and what is left of its speed after that, so its axle goes exactly where that rest takes it, however fast
//! it spins. One turn about the whole speed, a hair out of line with the axle, carries the axle round with the spin: past a
//! radian a step what a joint put right was then somewhere else at the step's end, and a crank at 4,000 r/min leant further out of
//! its bearing each step until it flew apart.

use kn_math::{DQuat, DVec3, det};

use crate::body::Body;

/// Whether a turn at `w` over `h` is so small, under two thousandths of a radian, that all of it may be taken as one: the spin and
/// the rest then come to the same to a millionth of a radian, and most of a machine's parts turn no faster.
pub(crate) fn calm(w: DVec3, h: f64) -> bool {
    h * h * w.length_squared() < 4e-6
}

/// One steady turn at `w`: how far the mean speed over a step of a point carried round is from the speed it starts with,
/// `(R x − x) / h − ω × x`, `R` the step's whole turn (Rodrigues' formula), `½ h ω × (ω × x)` for a small one.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
struct Turn {
    w: DVec3,
    /// What `ω × (ω × x)` and `ω × x` are taken by.
    twice: f64,
    once: f64,
}

impl Turn {
    fn new(w: DVec3, h: f64) -> Self {
        let t = h * h * w.length_squared();
        let (twice, once) = if t < 2.5e-3 {
            // Their series, to 1e-10 of them there.
            (0.5 * h * (1.0 - t / 12.0 * (1.0 - t / 30.0)), -t / 6.0 * (1.0 - t / 20.0))
        } else {
            let angle = det::sqrt(t);
            let (s, c) = det::sin_cos(angle);
            (h * (1.0 - c) / t, s / angle - 1.0)
        };
        Self { w, twice, once }
    }

    fn of(&self, x: DVec3) -> DVec3 {
        let along = self.w.cross(x);
        self.w.cross(along) * self.twice + along * self.once
    }
}

/// A fast body's motion over a step: its spin about its axle, then the rest of its speed. Found once a step for all the joints on it.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct Motion {
    h: f64,
    /// `None` for a body on no axle.
    spin: Option<Turn>,
    rest: Turn,
}

impl Motion {
    pub(crate) fn new(b: &Body, axle: Option<DVec3>, h: f64) -> Self {
        Self::at((b, axle), b.w, h)
    }

    /// The same for body `b` turning at `w`.
    pub(crate) fn at((b, axle): (&Body, Option<DVec3>), w: DVec3, h: f64) -> Self {
        let (spin, rest) = split(b, axle, w);
        Self { h, spin: (spin != DVec3::ZERO).then(|| Turn::new(spin, h)), rest: Turn::new(rest, h) }
    }

    /// [`Motion::of`] for a body that turns calmly at `w`.
    pub(crate) fn slow(w: DVec3, x: DVec3, h: f64) -> DVec3 {
        w.cross(w.cross(x)) * (0.5 * h)
    }

    /// How far the mean speed over the coming step of the point at `x` from the body's centre is from the speed it has.
    pub(crate) fn of(&self, x: DVec3) -> DVec3 {
        let Some(spin) = &self.spin else { return self.rest.of(x) };
        let bent = spin.of(x);
        let gone = (spin.w.cross(x) + bent) * self.h;
        bent + self.rest.of(x + gone) + self.rest.w.cross(gone)
    }
}

/// `w` as body `b`'s spin about its axle and what is left.
pub(crate) fn split(b: &Body, axle: Option<DVec3>, w: DVec3) -> (DVec3, DVec3) {
    let spin = axle.map_or(DVec3::ZERO, |axle| {
        let along = b.q * axle;
        along * w.dot(along)
    });
    (spin, w - spin)
}

/// How far body `b`'s axle goes round in a step of `h` at `w`: its spin goes with it. Left behind in the world, a wheel's spin was out of
/// line with its axle by all the axle had turned, and in a light gimbal, which cannot hold it back, that fed the axle's nod by
/// `√(1 + (h ω)²)` a step: it tumbled within twenty. What is on no axle turns about its speed, which stays.
pub(crate) fn carried((b, axle): (&Body, Option<DVec3>), w: DVec3, h: f64) -> DQuat {
    if axle.is_none() { DQuat::IDENTITY } else { turn(DQuat::IDENTITY, split(b, axle, w).1 * h) }
}

/// The most any point of body `b` sped up by over its last step, m/s: its centre's and its turning's at its farthest
/// surface, one on top of the other. Of its spin about its axle only what is off round moves to be seen: a shaft, a
/// rotor or a wheel turning up looks the same at every angle, and `√(3 ΔI/m)` is how far a bar about its middle or a
/// slab reaches past the round body inside it, `ΔI` its two moments' difference across the axle.
pub(crate) fn quickened((b, axle): (&Body, Option<DVec3>), least: f64) -> f64 {
    let (spin, rest) = split(b, axle, b.w - b.prev_w);
    let (spin, still) = (spin.length(), (b.v - b.prev_v).length() + rest.length() * b.bound_radius);
    let Some(axle) = axle.filter(|_| still + spin * b.bound_radius > least) else {
        return still + spin * b.bound_radius;
    };
    let (across, up) = axle.any_orthonormal_pair();
    let of = |a: DVec3, c: DVec3| a.dot(b.inertia * c);
    let off = kn_math::det::hypot(of(across, across) - of(up, up), 2.0 * of(across, up));
    still + spin * kn_math::det::min(kn_math::det::sqrt(3.0 * off / b.mass), b.bound_radius)
}

/// The attitude after `h` at the speed `w` of body `b` on its axle.
pub(crate) fn turned((b, axle): (&Body, Option<DVec3>), w: DVec3, h: f64) -> DQuat {
    if calm(w, h) {
        return turn(b.q, w * h);
    }
    let (spin, rest) = split(b, axle, w);
    turn(turn(b.q, spin * h), rest * h)
}

/// `q` turned by the rotation vector `t` (world), deterministically.
fn turn(q: DQuat, t: DVec3) -> DQuat {
    let square = t.length_squared();
    if square < 4e-6 {
        // The half angle's sine and cosine by their series, to the last bit there.
        let (s, c) = (0.5 - square / 48.0, 1.0 - square / 8.0 * (1.0 - square / 48.0));
        return if square > 0.0 { (DQuat::from_xyzw(t.x * s, t.y * s, t.z * s, c) * q).normalize() } else { q };
    }
    let angle = det::sqrt(square);
    let (s, c) = det::sin_cos(0.5 * angle);
    let a = t / angle * s;
    (DQuat::from_xyzw(a.x, a.y, a.z, c) * q).normalize()
}
