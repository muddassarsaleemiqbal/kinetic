//! Sharing a wanted push between contacts: the ground's forces that give the body a wanted force and a wanted moment
//! about its centre of mass, each contact pushing within its friction cone.
//!
//! With several contacts at once (a foot on a step and one below it, hands and knees on the ground) the push the
//! body needs, `F = m (a − g)` and its moment `L̇`, can be given in many ways, and some places cannot give it at all.
//! The forces are the ones nearest it: `min |A λ − b|² + ε |λ|²` with `λ ≥ 0` the push along the four edges of each
//! contact's friction pyramid (Stewart & Trinkle, *Int. J. Numer. Meth. Eng.* 39, 1996, the linearised cone; Kuindersma
//! et al., "Optimization-based locomotion planning, estimation, and control design for Atlas", *Auton. Robots* 40, 2016,
//! the same cost for a humanoid's contacts). The moment is weighed over a lever, so newtons and newton metres count
//! alike. Solved by cyclic coordinate descent, exact along each coordinate (Lawson & Hanson's non-negative least
//! squares by Hildreth's method), a fixed number of sweeps: the same contacts give the same forces bit for bit.

use kn_math::{DVec3, det};

/// A place the body may push the ground from.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Contact {
    /// Where, world.
    pub at: DVec3,
    /// The ground's normal there, a unit vector out of the ground.
    pub normal: DVec3,
    /// The friction coefficient to be used of it.
    pub friction: f64,
}

/// What the ground should give the body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Push {
    /// The force, world, N.
    pub force: DVec3,
    /// The moment about the centre of mass, world, N·m.
    pub moment: DVec3,
    /// The lever a moment is weighed over against a force, m: a moment missed by `M` costs as a force missed by
    /// `M / lever`.
    pub lever: f64,
    /// A direction whose force counts for more, over the others: `across · heed` with `across` a unit vector.
    pub heed: (DVec3, f64),
}

/// The sweeps of the solve.
const SWEEPS: usize = 60;
/// The cost of a force over that of missing the push.
const EASE: f64 = 1e-4;

/// The force at each of `contacts` that together give the body at centre of mass `centre` the push nearest `want`.
#[must_use]
pub fn share(contacts: &[Contact], centre: DVec3, want: &Push) -> Vec<DVec3> {
    let scale = 1.0 / det::max(want.lever, 1e-3);
    let (across, more) = want.heed;
    let heed = |f: DVec3| f + across * (f.dot(across) * (more - 1.0));
    // The edges of each cone: a unit push along each, and the moment it makes over the lever.
    let mut edges = Vec::with_capacity(4 * contacts.len());
    for c in contacts {
        let t = tangent(c.normal);
        let s = c.normal.cross(t);
        for d in [t, -t, s, -s] {
            let f = c.normal + d * c.friction;
            edges.push((heed(f), (c.at - centre).cross(f) * scale, 0.0, f));
        }
    }
    let (mut force, mut moment) = (heed(want.force), want.moment * scale);
    for _ in 0..SWEEPS {
        for (f, m, push, _) in &mut edges {
            let size = f.length_squared() + m.length_squared() + EASE;
            let more = (f.dot(force) + m.dot(moment) - EASE * *push) / size;
            let next = det::max(*push + more, 0.0);
            force -= *f * (next - *push);
            moment -= *m * (next - *push);
            *push = next;
        }
    }
    edges.chunks(4).map(|c| c.iter().fold(DVec3::ZERO, |a, (_, _, push, f)| a + *f * *push)).collect()
}

/// A unit vector across `n`.
fn tangent(n: DVec3) -> DVec3 {
    let a = if n.x.abs() < 0.9 { DVec3::X } else { DVec3::Z };
    (a - n * a.dot(n)).normalize_or(DVec3::Z)
}
