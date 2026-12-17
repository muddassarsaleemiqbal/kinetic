//! One step: the world and its coupled domains, in the phases' order (`Phase::ORDER`).

use std::time::Instant;

use rayon::prelude::*;

use kn_couple::Line;
use kn_physics::World;

use crate::{Domain, Split};

/// Milliseconds since `t`.
fn ms(t: Instant) -> f64 {
    t.elapsed().as_secs_f64() * 1e3
}

/// Steps `world` and the domains coupled to it, two kinds of them (`a` and `b`: real and phasor networks, say) by
/// `dt`, s, in the phases' order: every domain prepares the world's structure ([`Domain::prepare`]) and senses its
/// joints ([`crate::Phase::Read`]) and solves, its drive lines go to their joints with what it couples inside the
/// world's step ([`Domain::couple`], [`crate::Phase::Networks`]), the world steps ([`crate::Phase::Physics`]), and
/// every domain settles on the motion and commits ([`crate::Phase::Settle`]). `lines` is working space. Independent domains are
/// solved in parallel; each is deterministic on its own, so the results never depend on the threads.
///
/// One domain alone, with ports, is solved beside the world's contact search and committed beside its readout
/// (`World::step_coupled`), bit for bit as in turn. Returns where the time went.
pub fn step<A: Domain, B: Domain>(
    world: &mut World,
    (a, b): (&mut [A], &mut [B]),
    lines: &mut Vec<Line>,
    dt: f64,
) -> Split {
    let mut split = Split::default();
    if b.is_empty()
        && let [one] = a
        && one.ports() > 0
    {
        let start = Instant::now();
        one.prepare(world);
        one.sense(world);
        let awake = one.drives_awake(world);
        split.coupling = ms(start);
        let networks = &mut split.networks;
        let coupling = &mut split.coupling;
        world.step_coupled(
            awake,
            || {
                let t = Instant::now();
                one.solve(dt);
                *networks += ms(t);
                (one, networks, coupling)
            },
            |world, (one, _, c)| {
                let t = Instant::now();
                lines.clear();
                one.drive(lines);
                one.couple(world, lines);
                kn_couple::apply(world, lines);
                **c += ms(t);
            },
            |world, (one, _, c)| {
                let t = Instant::now();
                one.settle(world, dt);
                **c += ms(t);
            },
            |(one, networks, _)| {
                let t = Instant::now();
                one.commit();
                *networks += ms(t);
            },
        );
        // The overlapped time is charged to the networks once; physics is the rest of the wall time.
        split.physics = ms(start) - split.networks - split.coupling;
        return split;
    }
    let t = Instant::now();
    for c in a.iter_mut() {
        c.prepare(world);
    }
    for c in b.iter_mut() {
        c.prepare(world);
    }
    split.coupling += ms(t);
    // The domains run on every thread, whatever pool the world's step left this thread in (`kn_physics::wide`).
    {
        let w: &World = world;
        kn_physics::wide(|| {
            let t = Instant::now();
            a.par_iter_mut().for_each(|c| c.sense(w));
            b.par_iter_mut().for_each(|c| c.sense(w));
            split.coupling += ms(t);
            let t = Instant::now();
            a.par_iter_mut().for_each(|c| kn_physics::profile::phase("task: network solve", || c.solve(dt)));
            b.par_iter_mut().for_each(|c| kn_physics::profile::phase("task: network solve", || c.solve(dt)));
            split.networks += ms(t);
        });
    }
    let t = Instant::now();
    lines.clear();
    for c in a.iter_mut() {
        drive_and_couple(c, world, lines);
    }
    for c in b.iter_mut() {
        drive_and_couple(c, world, lines);
    }
    kn_couple::apply(world, lines);
    split.coupling += ms(t);
    let t = Instant::now();
    world.step();
    split.physics += ms(t);
    let w: &World = world;
    kn_physics::wide(|| {
        let t = Instant::now();
        a.par_iter_mut().for_each(|c| c.settle(w, dt));
        b.par_iter_mut().for_each(|c| c.settle(w, dt));
        split.coupling += ms(t);
        let t = Instant::now();
        a.par_iter_mut().for_each(|c| kn_physics::profile::phase("task: network commit", || c.commit()));
        b.par_iter_mut().for_each(|c| kn_physics::profile::phase("task: network commit", || c.commit()));
        split.networks += ms(t);
    });
    split
}

/// A domain's drive lines added to `lines`, and what it couples inside the world's step on its own lines alone.
fn drive_and_couple<D: Domain>(d: &mut D, world: &mut World, lines: &mut Vec<Line>) {
    let start = lines.len();
    d.drive(lines);
    if let Some(own) = lines.get_mut(start..) {
        d.couple(world, own);
    }
}
