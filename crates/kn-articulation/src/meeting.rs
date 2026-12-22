//! When a bushing or a mount next meets or leaves a snubber (`slide.rs`, `mounts.rs`).
//!
//! A snubber is a kink in its spring's force. A Runge-Kutta step taken across it reads the force on one side at some
//! stages and on the other at the rest, and errs in the work done by up to about `kₛ (v h)²`: thrown against snubbers
//! of 3 to 30 MN/m, a tonne on undamped springs gained 7 to 18 % of its energy in 2 s. So a step ends where the kink
//! is met (event location, as an integrator treats a discontinuity: Hairer, Nørsett and Wanner, *Solving Ordinary
//! Differential Equations I*, 2nd ed., 1993, section II.6), and the next begins on its far side: the force is then
//! smooth inside each step, however stiff the snubber. The place is found from the joint's rates and last
//! accelerations; what is left of the way after it, a small part of a step, errs by its own square.
//!
//! A bushing's own snubbers are stiff implicitly (`slide.rs`); a mount's are not (`mounts.rs`), so while one is engaged
//! the steps are at most [`SWING`] of its swing's radian: `ω² = Σ kₛ n·M⁻¹n` over the engaged snubbers, `n·M⁻¹n` the
//! give at the mount of the two links' own masses and inertias, more than the tree's, so `ω` is never under-read.

use kn_body::Pose;
use kn_math::{DQuat, DVec3, det};
use kn_units::{Meters, NewtonMetersPerRadian, NewtonsPerMeter, Radians};

use crate::joint::JointKind;
use crate::{JointPos, Link, Mount, Tree};

/// The shortest and longest share of what is left of a substep a meeting is looked for in: nearer, the kink is where
/// the step stands; later, its last sliver is not worth a step.
const WITHIN: (f64, f64) = (0.02, 0.98);

/// The most an engaged snubber's swing may turn in one step, `ω dt`: the fourth-order Runge-Kutta method then keeps an
/// undamped swing's energy to `(ω dt)⁶ / 72`, 2 in 10,000 a step.
const SWING: f64 = 0.5;

/// The stiffest a mount's snubbers are taken, as the turn of the swing they give together in one substep: a body then
/// sinks into one by `g (H / 16)²`, under a micron, for each `g` it meets it with, and a substep in contact is at most
/// `16 / SWING` steps. Steel on steel under a small part is stiffer, and no movement shows it.
const STIFFEST: f64 = 16.0;

/// One axis: its stretch, rate and acceleration, its free travel and whether a snubber stands past it.
struct Axis {
    at: [f64; 3],
    free: f64,
    stop: bool,
}

/// The first time within `span` that a point at `x`, moving at `v` and accelerating at `a`, is at `±free`.
fn meets(Axis { at: [x, v, a], free, stop }: Axis, span: f64) -> Option<f64> {
    // No meeting is within reach.
    if !stop || (x.abs() - free).abs() > (v.abs() + 0.5 * a.abs() * span) * span {
        return None;
    }
    let inside = |t: &f64| *t > WITHIN.0 * span && *t < WITHIN.1 * span;
    [free, -free]
        .into_iter()
        .flat_map(|to| {
            // ½ a t² + v t + (x − to) = 0, its roots without cancellation.
            let c = x - to;
            let disc = v * v - 2.0 * a * c;
            let q = -(v + if v < 0.0 { -1.0 } else { 1.0 } * det::sqrt(det::max(disc, 0.0)));
            let real = disc >= 0.0 && q != 0.0;
            [(real && a != 0.0).then(|| q / a), real.then(|| 2.0 * c / q)]
        })
        .flatten()
        .filter(inside)
        .reduce(det::min)
}

/// The earlier of the three axes' meetings.
fn first(x: [DVec3; 3], free: [f64; 3], stiffness: [f64; 3], span: f64) -> Option<f64> {
    let [x, v, a] = x.map(|x| x.to_array());
    x.iter()
        .zip(&v)
        .zip(&a)
        .zip(free.iter().zip(&stiffness))
        .filter_map(|(((&x, &v), &a), (&free, &k))| meets(Axis { at: [x, v, a], free, stop: k > 0.0 }, span))
        .reduce(det::min)
}

/// A mount's stretch, its rate and its acceleration along its own axes (its turn's own acceleration of the arm left
/// out).
fn stretch(m: &Mount, (travel, rot): (DVec3, DQuat), [v, w]: [DVec3; 2], [a, alpha]: [DVec3; 2]) -> [DVec3; 3] {
    let (arm, back) = (rot * m.at, m.axes.inverse());
    [travel + arm - m.at, v + w.cross(arm), a + alpha.cross(arm)].map(|x| back * x)
}

/// The stiffness of the snubbers of `m` engaged at the stretch `x` or about to be (sooner than a meeting is looked for,
/// [`WITHIN`]), the greatest axis's.
fn engaged(m: &Mount, [x, v, a]: [DVec3; 3], span: f64) -> f64 {
    let soon = WITHIN.0 * span;
    let then = (x + v * soon + a * (0.5 * soon * soon)).to_array();
    x.to_array()
        .iter()
        .zip(&then)
        .zip(m.travel.iter().zip(&m.snubber))
        .filter(|&((x, then), (free, _))| det::max(x.abs(), then.abs()) >= free.value())
        .map(|(_, (_, k))| k.value())
        .fold(0.0, det::max)
}

/// How much a link gives at `arm` (world) from its centre of mass to a unit push there, at most: `1/m + r²/I_least`.
fn give(l: &Link, arm: DVec3) -> f64 {
    let least = l.inertia.min_element();
    let turn = if least > 0.0 { arm.length_squared() / least } else { 0.0 };
    if l.mass > 0.0 { 1.0 / l.mass + turn } else { 0.0 }
}

impl Link {
    /// The time within `span` at which this link's bushing next meets or leaves a snubber, its parent's joint frame
    /// at `frame`; for mounts, also the longest step their engaged snubbers allow, `parent` the link they hang from.
    fn meeting(&self, frame: &Pose, parent: Option<&Self>, span: f64) -> Option<f64> {
        let (Some((_, desc)), JointPos::Bushing { travel, rot }, Some(slide)) =
            (self.joint, self.q, self.slide.as_deref())
        else {
            return None;
        };
        let JointKind::Bushing(b) = desc.kind else { return None };
        let back = frame.rotation.inverse();
        let v = [back * slide.rate, back * self.qd];
        let a = [back * slide.acc, back * self.dyn_.qdd];
        if !slide.mounts.is_empty() {
            let (mut met, mut swing) = (None, 0.0);
            for m in slide.mounts.iter().filter(|m| m.snubber.iter().any(|k| k.value() > 0.0)) {
                let x = stretch(m, (travel, rot), v, a);
                let (free, k) = (m.travel.map(Meters::value), m.snubber.map(NewtonsPerMeter::value));
                met = [met, first(x, free, k, span)].into_iter().flatten().reduce(det::min);
                let stiff = engaged(m, x, span);
                if stiff > 0.0 {
                    let at = frame.transform_point(travel + rot * m.at);
                    let own = give(self, at - self.pose.position);
                    swing += stiff * (own + parent.map_or(0.0, |p| give(p, at - p.pose.position)));
                }
            }
            let longest = (swing > 0.0).then(|| SWING / det::sqrt(swing)).filter(|dt| *dt < span);
            return [met, longest].into_iter().flatten().reduce(det::min);
        }
        let s = &b.snubber;
        let ([v, w], [a, alpha]) = (v, a);
        let along = first([travel, v, a], s.travel.map(Meters::value), s.linear.map(NewtonsPerMeter::value), span);
        let turn = kn_math::rotation_vector(rot);
        let about =
            first([turn, w, alpha], s.turn.map(Radians::value), s.angular.map(NewtonMetersPerRadian::value), span);
        [along, about].into_iter().flatten().reduce(det::min)
    }
}

impl Tree {
    /// Gives link `link`'s bushing `mounts`, from its joint's anchor in its joint's frame, in place of its own springs
    /// ([`crate::Slide::mounts`]), their snubbers no stiffer than a substep of `substep` can resolve ([`STIFFEST`]).
    pub fn hold_on_mounts(&mut self, link: usize, mounts: &[Mount], substep: f64) {
        let Some(l) = self.links.get(link) else { return };
        let Some((_, desc)) = l.joint else { return };
        let parent = if let crate::Parent::Link(p) = l.parent { self.links.get(p) } else { None };
        let count = f64::from(u32::try_from(mounts.len()).unwrap_or(u32::MAX));
        let held: Vec<Mount> = mounts
            .iter()
            .map(|m| {
                let at = l.pose.transform_point(desc.anchor_child + desc.frame_child * m.at);
                let own = give(l, at - l.pose.position);
                let both = own + parent.map_or(0.0, |p| give(p, at - p.pose.position));
                let turn = STIFFEST / substep;
                let most = if both > 0.0 && substep > 0.0 { turn * turn / (both * count) } else { f64::MAX };
                Mount { snubber: m.snubber.map(|k| NewtonsPerMeter::new(det::min(k.value(), most))), ..*m }
            })
            .collect();
        if let Some(slide) = self.links.get_mut(link).and_then(|l| l.slide.as_deref_mut()) {
            slide.mounts = held;
        }
    }

    /// The time within `span` at which one of the tree's bushings next meets or leaves a snubber, if one does.
    pub(crate) fn next_meeting(&self, statics: &[Pose], span: f64) -> Option<f64> {
        if !self.has_slides() {
            return None;
        }
        self.links
            .iter()
            .filter(|l| l.slide.is_some())
            .filter_map(|l| {
                let base = crate::kinematics::parent_pose(&self.links, statics, l.parent)?;
                let frame = base.compose(&crate::kinematics::parent_frame(&l.joint?.1));
                let parent = if let crate::Parent::Link(p) = l.parent { self.links.get(p) } else { None };
                l.meeting(&frame, parent, span)
            })
            .reduce(det::min)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A point at 1 mm moving at 1 m/s and slowed at 100 m/s² meets a gap of 3 mm at the lesser root of
    /// `50 t² − t + 0.002 = 0`, turns back at 10 ms and leaves it by the greater.
    #[test]
    fn a_meeting_is_the_quadratics_first_root() {
        let at = |x: f64, v: f64, span: f64| meets(Axis { at: [x, v, -100.0], free: 3e-3, stop: true }, span);
        let (near, far) = ((1.0 - 0.6_f64.sqrt()) / 100.0, (1.0 + 0.6_f64.sqrt()) / 100.0);
        assert!((at(1e-3, 1.0, 5e-3).unwrap() - near).abs() < 1e-12);
        // From past the gap at the same energy: only the way out is left.
        let t = 0.01;
        let (x, v) = (1e-3 + t - 50.0 * t * t, 1.0 - 100.0 * t);
        assert!((at(x, v, 0.02).unwrap() - (far - t)).abs() < 1e-12);
        assert!(at(1e-3, 1.0, 1e-3).is_none());
    }
}
