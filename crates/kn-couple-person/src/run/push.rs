//! A running stance's push ([`super`]).

use kn_math::{DVec3, det};
use kn_person_balance::lipm::{G, Stance};
use kn_person_body::Segment;
use kn_person_body::limits::strength_of;
use kn_person_motion::gait::Running;
use kn_physics::World;

use super::{Body, LEAN, LEAVES};
use crate::hold::{DRAWN, Posture};
use crate::leg::Leg;
use crate::rig::Person;
use crate::statics::Support;
use crate::step::minimum_jerk;

/// The share of the contact after which the push runs on as it is (estimate).
const SETTLED: f64 = 0.6;
/// The same for a leap's push, whose last part lifts it (tried at 0.6 to 0.85, §1503).
const SETTLED_LEAPING: f64 = 0.8;
/// The most the push's second harmonic is of its first: how far its peak moves forward or back in time (estimate).
const EARLY: f64 = 0.35;
/// The most a leg pushes, over the body's weight (estimate).
const MOST: f64 = 3.5;
/// The most the push leans from the upright, over its height: under a boot's friction on a hard floor (§345).
const LEANS: f64 = 0.6;
/// The share of the contact over which the push moves from under the ankle to the ball of the foot, and the ankle's share of
/// its strength that it takes.
const ROLLS: f64 = 0.774;
const ANKLE: f64 = 0.864;
/// The leg's drives while it pushes: a share of their stiffness and a damping ratio that only steady it (estimates).
const GIVES: (f64, f64) = (0.05, 0.1);
/// The same for a leap's: at a stride's damping the knee, straightening at 10 rad/s, holds itself back by nearly all that it pushes
/// (§1503).
const GIVES_LEAPING: (f64, f64) = (0.05, 0.05);
/// What rights the trunk, N·m/rad and N·m·s/rad, and the most of it, N·m; the most a sole twists, m of its load (estimates).
const RIGHTS: (f64, f64) = (940.0, 300.0);
const RIGHTS_MOST: f64 = 200.0;
const TWISTS: f64 = 0.04;

/// A stance under way.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) struct Push {
    pub(super) side: usize,
    /// Seconds since the foot came down.
    pub(super) t: f64,
    /// The flight it pushes into, s.
    pub(super) aerial: f64,
    /// Whether that is a leap.
    leap: bool,
    /// The push's first and second harmonic over the contact time, N.
    force: [f64; 2],
}

impl Push {
    pub(super) fn new(side: usize, aerial: f64, leap: bool) -> Self {
        Self { side, t: 0.0, aerial, leap, force: [0.0; 2] }
    }

    /// The push up at the share `s` of the contact, for a body of mass `m`, N.
    fn up(&self, s: f64, m: f64) -> f64 {
        let (a, [one, two]) = (core::f64::consts::PI * s, self.force);
        det::clamp(one * det::sin(a) + two * det::sin(2.0 * a), 0.0, MOST * m * G)
    }
}

impl Person {
    /// The foot that stands pushes the body on, from ground at `ground` to ground `rise` higher.
    pub(super) fn push_on(
        &self,
        world: &World,
        (push, ground, rise): (&mut Push, f64, f64),
        step: &Running,
        body: &Body,
        posture: &mut Posture,
    ) {
        let stance = Stance::of(&self.layout);
        let (contact, m) = (step.contact.value(), stance.mass.value() + self.carried_mass());
        let leg = Leg::of(push.side);
        let s = det::clamp(push.t / contact, 0.0, 1.0);
        if s < if push.leap { SETTLED_LEAPING } else { SETTLED } {
            let faster = 0.5 * G * push.aerial - body.v.y;
            let higher = ground + rise + LEAVES * stance.height.value() - body.at.y - body.v.y * (contact - push.t);
            push.force = harmonics(contact, push.t, [faster, higher]).map(|f| m * f);
        }
        let up = push.up(s, m);
        let poses =
            (self.pose_of(world, leg.foot), self.pose_of(world, leg.hip.child()), self.pose_of(world, Segment::Pelvis));
        let (Some(ankle), (Some(foot), Some(thigh), Some(pelvis))) = (self.ankle(world, leg.ankle), poses) else {
            return;
        };
        let holds = ANKLE * strength_of(leg.ankle, self.layout.build).extension.value() / det::max(up, 1.0);
        let ahead = det::min(stance.foot.ahead.value() * minimum_jerk(s / ROLLS), holds);
        let at = ankle + foot * (DVec3::X * ahead - DVec3::Y * self.sole_plan().ankle.value());
        let to = body.at - at;
        let height = det::max(to.y, 0.3);
        // At the centre of mass, but for what turns the body about it to right the trunk.
        let rights = self.rights(world, body.heading, LEAN).unwrap_or(DVec3::ZERO);
        let slope = (DVec3::new(to.x, 0.0, to.z) + DVec3::Y.cross(rights) / det::max(up, 1.0)) / height;
        let line = slope.clamp_length_max(LEANS) + DVec3::Y;
        let up = det::min(up, self.carries(world, leg, at, line, DRAWN));
        let force = line * up;
        posture.gravity = Some(-force / m);
        let twist = det::clamp(rights.y, -TWISTS * up, TWISTS * up);
        if let Some(f) = posture.feet.get_mut(push.side) {
            *f = Some(Support { at, force, twist });
        }
        // The leg's own drives aim where it is: held to a posture they would keep the thigh from sweeping under the body.
        if let Some(rest) = self.rest.get(leg.hip.index()) {
            posture.set(leg.hip, pelvis.inverse() * thigh * rest.inverse());
        }
        let bent = self.flexion(world, leg.knee).unwrap_or(0.0);
        if let Some(axis) = self.axes.get(leg.knee.index()).and_then(|a| a.first().copied()) {
            posture.set(leg.knee, kn_math::DQuat::from_axis_angle(axis, bent));
        }
        if let Some(q) = self.foot_offset(world, leg, foot) {
            posture.set(leg.ankle, q);
        }
        if let Some(k) = posture.giving.get_mut(push.side) {
            *k = Some(if push.leap { GIVES_LEAPING } else { GIVES });
        }
    }

    /// The most push up along `line` (its height 1) through `at` that `leg`'s hip and knee carry, N: asked for more, they would
    /// give a push of another direction.
    pub(crate) fn carries(&self, world: &World, leg: Leg, at: DVec3, line: DVec3, drawn: f64) -> f64 {
        let mut most = f64::INFINITY;
        for joint in [leg.hip, leg.knee] {
            let (Some(a), Some(axes), Some(parent)) =
                (self.anchor(world, joint), self.axes.get(joint.index()), self.pose_of(world, joint.parent()))
            else {
                continue;
            };
            let turns = (at - a).cross(line).dot(parent * axes[0]);
            let caps = strength_of(joint, self.layout.build);
            let cap = if turns > 0.0 { caps.extension } else { caps.flexion };
            most = det::min(most, drawn * cap.value() / det::max(turns.abs(), 1e-6));
        }
        most
    }

    /// The turning moment, world, N·m, that brings the pelvis to its lean ahead by `lean` rad, facing `heading`.
    pub(crate) fn rights(&self, world: &World, heading: DVec3, lean: f64) -> Option<DVec3> {
        let body = self.body(Segment::Pelvis)?;
        let lean = kn_math::DQuat::from_axis_angle(DVec3::Y.cross(heading), lean);
        let off = kn_math::rotation_vector(world.pose(body)?.rotation * (lean * self.upright).inverse());
        let (_, w) = world.velocity(body)?;
        let (k, d) = RIGHTS;
        Some(-(off * k + w * d).clamp_length_max(RIGHTS_MOST))
    }
}

/// The two harmonics `f₁ sin(π t/T) + f₂ sin(2π t/T)`, N/kg, that from `t` to the contact's end `T` change the speed up by
/// `faster` and carry the body `higher` than that speed alone would, against gravity. The second is no more than [`EARLY`] of the
/// first, and the speed goes before the height.
fn harmonics(contact: f64, t: f64, [faster, higher]: [f64; 2]) -> [f64; 2] {
    let left = contact - t;
    // The integrals of `sin(k t)` and of `(T − t) sin(k t)` over what is left.
    let of = |k: f64, end: f64| [(det::cos(k * t) - end) / k, left * det::cos(k * t) / k + det::sin(k * t) / (k * k)];
    let k = core::f64::consts::PI / contact;
    let ([a, c], [b, d]) = (of(k, -1.0), of(2.0 * k, 1.0));
    let (speed, height) = (faster + G * left, higher + 0.5 * G * left * left);
    let share = (a * height - speed * c) / (speed * d - b * height);
    let share = if share.is_finite() { det::clamp(share, -EARLY, EARLY) } else { 0.0 };
    let first = det::max(speed / det::max(a + b * share, 1e-3), 0.0);
    [first, first * share]
}

#[cfg(test)]
mod tests {
    use super::{G, harmonics};

    /// From rest to rest at the same height the push is the weight's impulse: `f₁ = g π/2` and no second harmonic. Asked at
    /// touchdown for 0.3 m/s up from 0.4 m/s down, the push integrated over the contact gives both the speed and the height.
    #[test]
    fn a_stance_gives_the_speed_and_the_height_asked() {
        let [one, two] = harmonics(0.2, 0.0, [0.0, 0.0]);
        assert!((one / (G * core::f64::consts::FRAC_PI_2) - 1.0).abs() < 1e-12 && two.abs() < 1e-9, "{one} {two}");
        let (contact, v0) = (0.2, -0.4);
        // It leaves the ground 5 mm higher than it came down.
        let f = harmonics(contact, 0.0, [0.7, 0.005 - v0 * contact]);
        let (mut v, mut y) = (v0, 0.0);
        let n = 20_000_u32;
        let h = contact / f64::from(n);
        for k in 0..n {
            let a = core::f64::consts::PI * (f64::from(k) + 0.5) / f64::from(n);
            v += (f[0] * a.sin() + f[1] * (2.0 * a).sin() - G) * h;
            y += v * h;
        }
        assert!((v - 0.3).abs() < 1e-3 && (y - 0.005).abs() < 1e-3, "{v} {y} {f:?}");
    }
}
