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
/// A domain that keeps its step's start ([`Domain::keep`]) finishes its commit first ([`Domain::finish`]), and if its
/// commit departed from the line it coupled the world's step on ([`Domain::departed`]) the step is taken again from
/// the world kept as it was handed to its step, that domain linearised where its try ended ([`Domain::retry`]), at
/// most [`MOST_RETRIES`] times (`docs/decisions.md` §138); every domain commits once, after the last try.
///
/// One domain alone, with ports, is solved beside the world's contact search and committed (if it kept, finished, and
/// committed unless it departed) beside its readout (`World::step_coupled`). Returns where the time went.
pub fn step<A: Domain, B: Domain>(
    world: &mut World,
    (a, b): (&mut [A], &mut [B]),
    lines: &mut Vec<Line>,
    dt: f64,
) -> Split {
    let mut split = Split::default();
    let t = Instant::now();
    for c in a.iter_mut() {
        c.prepare(world);
    }
    for c in b.iter_mut() {
        c.prepare(world);
    }
    let (keep_a, keep_b): (Vec<bool>, Vec<bool>) = kn_physics::profile::phase("coupling: domains kept", || {
        (a.iter_mut().map(|c| c.keep(world)).collect(), b.iter_mut().map(|c| c.keep(world)).collect())
    });
    let keeping = keep_a.iter().chain(&keep_b).any(|&k| k);
    split.coupling += ms(t);
    if b.is_empty()
        && let [one] = a
        && one.ports() > 0
    {
        if !keeping {
            alone(world, one, lines, dt, &mut split, None);
            return split;
        }
        let mut start = None;
        let committed = alone(world, one, lines, dt, &mut split, Some(&mut start));
        if let Some(start) = start {
            if !committed {
                retake(world, (a, b), (&keep_a, &keep_b), lines, dt, &mut split, &start);
            }
            // Given back by whichever thread has nothing to do: a yard's is some thousands of pieces of memory.
            rayon::spawn(move || drop(start));
        }
        return split;
    }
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
    if !keeping {
        attempt(world, (a, b), None, lines, dt, &mut split, None);
        return split;
    }
    // The world as its step found it, kept while a domain may take the step again (`Domain::keep`).
    let mut start: Option<World> = None;
    attempt(world, (a, b), Some((&keep_a, &keep_b)), lines, dt, &mut split, Some(&mut start));
    if let Some(start) = start {
        retake(world, (a, b), (&keep_a, &keep_b), lines, dt, &mut split, &start);
    }
    split
}

/// After the first try, the domains that kept (`kept`) finished: the step taken again from `start` (the world as the
/// step found it) while any of them departed, at most [`MOST_RETRIES`] times, and then every domain committed.
fn retake<A: Domain, B: Domain>(
    world: &mut World,
    (a, b): (&mut [A], &mut [B]),
    (keep_a, keep_b): (&[bool], &[bool]),
    lines: &mut Vec<Line>,
    dt: f64,
    split: &mut Split,
    start: &World,
) {
    let mut tries = 0;
    loop {
        let departed_a: Vec<bool> = a.iter().zip(keep_a).map(|(c, &k)| k && c.departed()).collect();
        let departed_b: Vec<bool> = b.iter().zip(keep_b).map(|(c, &k)| k && c.departed()).collect();
        if tries >= MOST_RETRIES || !departed_a.iter().chain(&departed_b).any(|&d| d) {
            break;
        }
        tries += 1;
        let t = Instant::now();
        world.clone_from(start);
        split.coupling += ms(t);
        let w: &World = world;
        kn_physics::wide(|| {
            let t = Instant::now();
            retry_where(a, keep_a, &departed_a, w, dt);
            retry_where(b, keep_b, &departed_b, w, dt);
            split.networks += ms(t);
        });
        attempt(world, (a, b), Some((keep_a, keep_b)), lines, dt, split, None);
    }
    kn_physics::wide(|| {
        let t = Instant::now();
        commit_all(a);
        commit_all(b);
        split.networks += ms(t);
    });
}

/// One try of the step: every domain's lines and what it couples on the world, the world kept as its step finds it
/// into `start` if asked and not kept yet, the world's step, every domain settled, and then every domain committed, or
/// with `finish` the domains it picks finished (`Domain::finish`) and the others left to commit after the last try.
fn attempt<A: Domain, B: Domain>(
    world: &mut World,
    (a, b): (&mut [A], &mut [B]),
    finish: Option<(&[bool], &[bool])>,
    lines: &mut Vec<Line>,
    dt: f64,
    split: &mut Split,
    start: Option<&mut Option<World>>,
) {
    let t = Instant::now();
    lines.clear();
    for c in a.iter_mut() {
        drive_and_couple(c, world, lines);
    }
    for c in b.iter_mut() {
        drive_and_couple(c, world, lines);
    }
    kn_couple::apply(world, lines);
    if let Some(start) = start
        && start.is_none()
    {
        *start = Some(kn_physics::profile::phase("coupling: world kept", || world.clone()));
    }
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
        match finish {
            Some((fa, fb)) => {
                finish_where(a, fa);
                finish_where(b, fb);
            }
            None => {
                commit_all(a);
                commit_all(b);
            }
        }
        split.networks += ms(t);
    });
}

/// The most times a step is taken again for domains whose commits departed from their lines (`Domain::departed`):
/// each try is linearised where the domain's search puts it from the try before (`kn_couple::Search`: a Newton
/// iteration on the coupled step, safeguarded where tries turn back), and the last try stands whether or not it
/// departed.
pub const MOST_RETRIES: u32 = 8;

/// Every domain committed, side by side.
fn commit_all<D: Domain>(domains: &mut [D]) {
    domains.par_iter_mut().for_each(|c| {
        kn_physics::profile::phase("task: network commit", || c.commit());
    });
}

/// The domains `which` picks finished (`Domain::finish`), side by side.
fn finish_where<D: Domain>(domains: &mut [D], which: &[bool]) {
    domains.par_iter_mut().zip(which).filter(|(_, w)| **w).for_each(|(c, _)| {
        kn_physics::profile::phase("task: network commit", || c.finish());
    });
}

/// The domains that kept (`kept`) taken back to the step's start on `world` and solved again, each linearised where
/// its try ended if it departed (`departed`), side by side.
fn retry_where<D: Domain>(domains: &mut [D], kept: &[bool], departed: &[bool], world: &World, dt: f64) {
    domains.par_iter_mut().zip(kept).zip(departed).filter(|((_, k), _)| **k).for_each(|((c, _), d)| {
        kn_physics::profile::phase("task: network solve", || c.retry(world, *d, dt));
    });
}

/// One domain alone, with ports: solved beside the world's contact search and committed beside its readout
/// (`World::step_coupled`). If it kept (`Domain::keep`), the world goes into `keep` as the step finds it, and it finishes there instead
/// and commits only if it did not depart (`Domain::departed`). Whether it committed.
fn alone<D: Domain>(
    world: &mut World,
    one: &mut D,
    lines: &mut Vec<Line>,
    dt: f64,
    split: &mut Split,
    keep: Option<&mut Option<World>>,
) -> bool {
    let kept = keep.is_some();
    // What the step has spent before this, which `split` holds already.
    let before = split.networks + split.coupling;
    let start = Instant::now();
    one.sense(world);
    let awake = one.drives_awake(world);
    split.coupling += ms(start);
    let networks = &mut split.networks;
    let coupling = &mut split.coupling;
    let mut committed = false;
    world.step_coupled(
        awake,
        keep,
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
            if kept {
                one.finish();
            }
            if !kept || !one.departed() {
                one.commit();
                committed = true;
            }
            *networks += ms(t);
        },
    );
    // The overlapped time is charged to the networks once; physics is the rest of the wall time.
    split.physics = ms(start) - (split.networks + split.coupling - before);
    committed
}

/// A domain's drive lines added to `lines`, and what it couples inside the world's step on its own lines alone.
fn drive_and_couple<D: Domain>(d: &mut D, world: &mut World, lines: &mut Vec<Line>) {
    let start = lines.len();
    d.drive(lines);
    if let Some(own) = lines.get_mut(start..) {
        d.couple(world, own);
    }
}
