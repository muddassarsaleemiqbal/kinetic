//! What a machine's joints make of its bodies, found once for as long as it is made so.

use kn_math::{DVec3, det};

use crate::body::Body;
use crate::model::Kind;
use crate::rows::Joint;

/// Each body's axle: the hinge it hangs on, or else the first it carries; what is fixed to such a body goes round on the same.
pub(crate) fn axles(bodies: usize, joints: &[Joint]) -> Vec<Option<DVec3>> {
    let mut axles = vec![None; bodies];
    for (child, j) in [true, false].into_iter().flat_map(|c| joints.iter().map(move |j| (c, j))) {
        let (at, frame) = if child { (j.b, j.fb) } else { (j.a, j.fa) };
        if let (Kind::Hinge, Some(b)) = (j.kind, axles.get_mut(at)) {
            b.get_or_insert(frame * DVec3::X);
        }
    }
    for j in joints.iter().filter(|j| j.kind == Kind::Fixed) {
        let axle = |i: usize| axles.get(i).copied().flatten();
        let (to, along) = match (axle(j.a), axle(j.b)) {
            (Some(on_a), None) => (j.b, j.fb * (j.fa.inverse() * on_a)),
            (None, Some(on_b)) => (j.a, j.fa * (j.fb.inverse() * on_b)),
            _ => continue,
        };
        if let Some(b) = axles.get_mut(to) {
            *b = Some(along);
        }
    }
    axles
}

/// A body in the walk over the joints ([`carried`]).
#[derive(Clone, Default)]
struct Met {
    /// The joints that lead from it, each with the body at its other end.
    leads: Vec<(usize, usize)>,
    /// When it was met, from 1, and when the first was that it or one past it also leads back to.
    when: usize,
    low: usize,
    /// The mass met by way of it, its own with it.
    past: f64,
    /// The body its walk began at.
    first: usize,
}

/// Tells each joint what share each of its bodies is of the mass that hangs together on that side of it: what is past the joint where
/// nothing else joins the two sides, and the whole where something does (a bridge of the graph: Tarjan, "A note on finding the
/// bridges of a graph", *Inf. Process. Lett.* 2(6), 1974). The ground joins nothing.
pub(crate) fn carried(bodies: &[Body], joints: &mut [Joint]) {
    let moves = |i: usize| bodies.get(i).is_some_and(|b| !b.fixed);
    let mass = |i: usize| bodies.get(i).map_or(0.0, |b| b.mass);
    let mut met = vec![Met::default(); bodies.len()];
    for (ji, j) in joints.iter().enumerate().filter(|(_, j)| moves(j.a) && moves(j.b) && j.a != j.b) {
        for (from, to) in [(j.a, j.b), (j.b, j.a)] {
            if let Some(m) = met.get_mut(from) {
                m.leads.push((ji, to));
            }
        }
    }
    // The body on the far side of each joint that alone joins its two sides.
    let mut far = vec![None; joints.len()];
    let mut when = 0;
    for first in 0..bodies.len() {
        if !moves(first) || met.get(first).is_none_or(|m| m.when > 0) {
            continue;
        }
        let mut way = vec![(first, None, 0)];
        while let Some(&mut (at, by, ref mut next)) = way.last_mut() {
            let Some(here) = met.get_mut(at) else { break };
            if here.when == 0 {
                when += 1;
                (here.when, here.low, here.past, here.first) = (when, when, mass(at), first);
            }
            if let Some(&(joint, to)) = here.leads.get(*next) {
                *next += 1;
                let there = met.get(to).map_or(0, |m| m.when);
                if there == 0 {
                    way.push((to, Some(joint), 0));
                } else if by != Some(joint)
                    && let Some(here) = met.get_mut(at)
                {
                    here.low = here.low.min(there);
                }
                continue;
            }
            let (low, past, came) = (here.low, here.past, here.when);
            let _ = way.pop();
            if let Some(&(back, ..)) = way.last()
                && let Some(b) = met.get_mut(back)
            {
                b.low = b.low.min(low);
                b.past += past;
                if low == came
                    && let Some(f) = by.and_then(|j| far.get_mut(j))
                {
                    *f = Some(at);
                }
            }
        }
    }
    for (j, far) in joints.iter_mut().zip(far) {
        let whole = |i: usize| met.get(i).and_then(|m| met.get(m.first)).map_or(0.0, |m| m.past);
        let (a, b) = (j.a, j.b);
        j.carries = [a, b].map(|i| {
            let side = match far.and_then(|f| met.get(f).map(|m| (f, m.past))) {
                Some((f, past)) if f == i => past,
                Some((_, past)) => whole(i) - past,
                None => whole(i),
            };
            if side > 0.0 { det::min(mass(i) / side, 1.0) } else { 1.0 }
        });
    }
}

#[cfg(test)]
mod tests {
    use super::carried;
    use crate::model::{JointDesc, Kind};
    use crate::{BodyDesc, Model, Settings, Solver};
    use kn_geom::Shape;
    use kn_math::{DQuat, DVec3};

    /// Bodies of 1, 2, 4, 8 and 16 kg over the ground: the first four in a ring, the fifth hung on the fourth, the first on the ground. In the
    /// ring each is its share of all 31 kg; past the last joint the fifth hangs alone, and the ring, 15 kg, is what is left.
    #[test]
    fn a_joint_knows_what_hangs_on_either_side_of_it() {
        let body = |mass: f64| BodyDesc {
            mass,
            inertia: DVec3::ONE,
            position: DVec3::ZERO,
            rotation: DQuat::IDENTITY,
            velocity: DVec3::ZERO,
            angular_velocity: DVec3::ZERO,
            shape: Shape::Box { half_extents: DVec3::splat(0.1) },
            friction: 0.0,
            group: 1,
            fixed: mass == 0.0,
            collides: false,
        };
        let mut model = Model { bodies: [0.0, 1.0, 2.0, 4.0, 8.0, 16.0].map(body).to_vec(), ..Model::default() };
        for (parent, child) in [(0, 1), (1, 2), (2, 3), (3, 4), (4, 1), (4, 5)] {
            model.joints.push(JointDesc {
                parent,
                child,
                kind: Kind::Hinge,
                anchor_parent: DVec3::ZERO,
                frame_parent: DQuat::IDENTITY,
                anchor_child: DVec3::ZERO,
                frame_child: DQuat::IDENTITY,
                stiffness: 0.0,
                damping: 0.0,
                friction: 0.0,
                limits: None,
                start: 0.0,
            });
        }
        let mut s = Solver::new(&model, Settings::default());
        carried(&s.bodies, &mut s.joints);
        let shares: Vec<_> = s.joints.iter().map(|j| j.carries).collect();
        let part = |m: f64| m / 31.0;
        let ring = [[1.0, 2.0], [2.0, 4.0], [4.0, 8.0], [8.0, 1.0]].map(|m| m.map(part));
        assert_eq!(shares[1..5], ring);
        assert_eq!([shares[0][1], shares[5][0], shares[5][1]], [part(1.0), 8.0 / 15.0, 1.0]);
    }
}
