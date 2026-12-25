//! The fuzzer: seeded random cases that each build a small world or network, step it, and check the invariants
//! after every step:
//!
//! - no panic (the driver catches one and reports its seed);
//! - no NaN or infinity in any pose, velocity or potential;
//! - no explosion: no body faster than ten times the fastest at the start (and 200 m/s), and no tree fault;
//! - conservation: the mechanical energy never gains more than 5 % of the case's energy scale (contacts and joints
//!   only dissipate); every network converges, its imbalance within tolerance at every commit;
//!   a hull on still water gains nothing from it, and no soil is made or lost by a bucket;
//! - determinism: the same seed gives the same hash, and on one thread.
//!
//! The cases ([`Case`]) cover floating nodes, zero-length parts, stiffness ratios of 1e9 and more, singular
//! circuits, broken loops, joints at their limits, the extremes of what a player can build (the core's real-world
//! ranges, `kn_physics::limits`: parts from 5 mm, foam to osmium, mass ratios across a joint up to 10,000), fast
//! bodies (100 m/s) and topology changes mid-run. A body outside those ranges is the fuzzer's fault (owner,
//! 2026-12-11; `docs/decisions.md` §19). A case's seed reproduces it exactly: `just fuzz-seed <seed>`.

mod afloat;
pub(crate) mod circuits;
mod diggers;
mod linkages;
mod loops;
mod oil;
mod people;
mod physics;
mod ropes;

use crate::hash::Hasher;
use crate::rng::Rng;

/// Steps a case runs: a second.
pub const STEPS: u32 = 240;

/// Seeds from here on run hoists: those below keep the cases they have always run.
pub const HOISTS: u64 = 1_000_000_000;

/// Seeds from here on run hydraulic machines.
pub const OILS: u64 = 2_000_000_000;

/// Seeds from here on run vehicles.
pub const DRIVES: u64 = 3_000_000_000;

/// Seeds from here on run linkages.
pub const LINKAGES: u64 = 4_000_000_000;

/// Seeds from here on run closed linkages.
pub const LOOPS: u64 = 5_000_000_000;

/// Seeds from here on run people.
pub const PEOPLE: u64 = 10_000_000_000;

/// Seeds from here on run hulls.
pub const AFLOATS: u64 = 11_000_000_000;

/// Seeds from here on run buckets.
pub const DIGGERS: u64 = 12_000_000_000;

/// A case's kind.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Case {
    /// A chain of random joints, shapes and masses, sometimes closing loops, at limits, with huge velocities.
    Chain,
    /// A pile of boxes of real sizes and materials.
    Pile,
    /// A random DC network: floating nodes, 1e-6 to 1e9 Ω, sources in parallel, switching mid-run.
    Circuit,
    /// A hydraulic cylinder or a DC motor on a joint, its load of a real material from 0.2 to 2 m across.
    Coupled,
    /// A rope over drums, sheaves, bars and a block to a load, worked, let go and cut (seeds from [`HOISTS`]).
    Hoist,
    /// Pumps, valves, hoses, cylinders and motors, their valves thrown at random (seeds from [`OILS`]).
    Oil,
    /// A car, a pickup or a truck of random make on rolling, patchy ground, driven at random (seeds from [`DRIVES`]).
    Drive,
    /// Members on joints that rub, with springs, stops, dampers and gears on them (seeds from [`LINKAGES`]).
    Linkage,
    /// Four-bars and cylinders pinned in loops, with the same on them (seeds from [`LOOPS`]).
    Loops,
    /// Someone walking, running, jumping or bent low on a yard with blocks, blown on, pushed and struck (seeds from [`PEOPLE`]).
    People,
    /// A hull of any size and weight afloat, dropped or thrown at the sea, pushed about and flooded (seeds from [`AFLOATS`]).
    Afloat,
    /// A bucket of any size pushed, sunk, tilted and emptied in ground of random layers (seeds from [`DIGGERS`]).
    Dig,
}

impl Case {
    /// Every case.
    pub const ALL: [Self; 12] = [
        Self::Chain,
        Self::Pile,
        Self::Circuit,
        Self::Coupled,
        Self::Hoist,
        Self::Oil,
        Self::Drive,
        Self::Linkage,
        Self::Loops,
        Self::People,
        Self::Afloat,
        Self::Dig,
    ];

    /// Its name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Chain => "chain",
            Self::Pile => "pile",
            Self::Circuit => "circuit",
            Self::Coupled => "coupled",
            Self::Hoist => "hoist",
            Self::Oil => "oil",
            Self::Drive => "drive",
            Self::Linkage => "linkage",
            Self::Loops => "loops",
            Self::People => "people",
            Self::Afloat => "afloat",
            Self::Dig => "dig",
        }
    }

    /// The case a seed runs.
    #[must_use]
    pub fn of(seed: u64) -> Self {
        if seed >= DIGGERS {
            return Self::Dig;
        }
        if seed >= AFLOATS {
            return Self::Afloat;
        }
        if seed >= PEOPLE {
            return Self::People;
        }
        if seed >= LOOPS {
            return Self::Loops;
        }
        if seed >= LINKAGES {
            return Self::Linkage;
        }
        if seed >= DRIVES {
            return Self::Drive;
        }
        if seed >= OILS {
            return Self::Oil;
        }
        if seed >= HOISTS {
            return Self::Hoist;
        }
        let n = usize::try_from(seed % 4).unwrap_or(0);
        Self::ALL.get(n).copied().unwrap_or(Self::Chain)
    }
}

/// An invariant broken.
#[derive(Clone, Debug, PartialEq)]
pub struct Failure {
    /// The case's seed.
    pub seed: u64,
    /// Its kind.
    pub case: Case,
    /// The step it failed at.
    pub step: u32,
    /// What failed.
    pub what: String,
}

/// A case built and ready to step: it steps itself and checks its own invariants, and hashes its state.
pub(crate) trait Trial {
    /// One step at `step`; `Err` with what failed.
    fn step(&mut self, step: u32) -> Result<(), String>;
    /// Its state.
    fn hash(&self, h: &mut Hasher);
}

/// Builds the case for `seed`, its sizes `last` of their last digits larger ([`Rng::nudged`]); what the core refused, if it
/// refused a body (the fuzzer draws only real values).
fn trial(seed: u64, last: i32) -> Result<Box<dyn Trial>, String> {
    let mut rng = Rng::nudged(seed, last);
    Ok(match Case::of(seed) {
        Case::Chain => Box::new(physics::chain(&mut rng)?),
        Case::Pile => Box::new(physics::pile(&mut rng)?),
        Case::Circuit => Box::new(circuits::circuit(&mut rng)),
        Case::Coupled => Box::new(physics::coupled(&mut rng)?),
        Case::Hoist => Box::new(ropes::hoist(&mut rng)?),
        Case::Oil => Box::new(physics::oil(&mut rng)?),
        Case::Linkage => Box::new(linkages::linkage(&mut rng)?),
        Case::Loops => Box::new(loops::closed(&mut rng)?),
        Case::People => Box::new(people::someone(&mut rng)?),
        Case::Afloat => Box::new(afloat::afloat(&mut rng)?),
        Case::Dig => Box::new(diggers::digger(&mut rng)?),
        Case::Drive => Box::new(crate::traction::bench::car::wild(&mut rng)?),
    })
}

/// Runs the case for `seed` for `steps` steps; its hash, or the first invariant it broke.
fn run_for(seed: u64, steps: u32) -> Result<u64, Failure> {
    run_nudged(seed, 0, steps)
}

/// Runs the case for `seed` once, each of its sizes `last` of its last digits larger. A case that was mended and holds only as it
/// was drawn is not mended.
///
/// # Errors
///
/// The first invariant broken.
pub fn hold_nudged(seed: u64, last: i32) -> Result<(), Failure> {
    run_nudged(seed, last, STEPS).map(|_| ())
}

fn run_nudged(seed: u64, last: i32, steps: u32) -> Result<u64, Failure> {
    let mut t = trial(seed, last).map_err(|what| Failure { seed, case: Case::of(seed), step: 0, what })?;
    for step in 0..steps {
        t.step(step).map_err(|what| Failure { seed, case: Case::of(seed), step, what })?;
    }
    let mut h = Hasher::default();
    t.hash(&mut h);
    Ok(h.finish())
}

/// Runs the case for `seed` in a pool of its own of `threads` workers (the world's steps run on that pool's workers,
/// `kn-physics`, `world/pool.rs`), returning its state's hash, and the workers the pool had.
///
/// # Errors
///
/// The first invariant broken, or a pool that could not be made.
pub fn run_on(seed: u64, threads: usize) -> Result<(u64, usize), Failure> {
    let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().map_err(|e| Failure {
        seed,
        case: Case::of(seed),
        step: 0,
        what: format!("no pool of {threads}: {e}"),
    })?;
    pool.install(|| run_for(seed, STEPS).map(|hash| (hash, rayon::current_num_threads())))
}

/// Runs the case for `seed` for `seconds` of its own time, once (the gate's row S2: most faults that a second does not show are slow
/// ones, a drift or something that gathers); its state's hash.
///
/// # Errors
///
/// The first invariant broken.
pub fn run_long(seed: u64, seconds: u32) -> Result<u64, Failure> {
    run_for(seed, seconds * STEPS)
}

/// The seeds of `case`, from its `first` on.
pub fn seeds(case: Case, first: u64) -> impl Iterator<Item = u64> {
    let (base, every) = match case {
        Case::Chain => (0, 4),
        Case::Pile => (1, 4),
        Case::Circuit => (2, 4),
        Case::Coupled => (3, 4),
        Case::Hoist => (HOISTS, 1),
        Case::Oil => (OILS, 1),
        Case::Drive => (DRIVES, 1),
        Case::Linkage => (LINKAGES, 1),
        Case::Loops => (LOOPS, 1),
        Case::People => (PEOPLE, 1),
        Case::Afloat => (AFLOATS, 1),
        Case::Dig => (DIGGERS, 1),
    };
    (first..).map(move |n| base + n * every)
}

/// Runs the case for `seed`, and again (on one thread too when `one_thread`) to check its determinism.
///
/// # Errors
///
/// The first invariant broken.
pub fn run(seed: u64, one_thread: bool) -> Result<(), Failure> {
    let first = run_for(seed, STEPS)?;
    let again = run_for(seed, STEPS)?;
    let fail = |what: String| Failure { seed, case: Case::of(seed), step: STEPS, what };
    if again != first {
        return Err(fail(format!("not deterministic: {first:016x} then {again:016x}")));
    }
    if one_thread && let Ok(pool) = rayon::ThreadPoolBuilder::new().num_threads(1).build() {
        let one = pool.install(|| run_for(seed, STEPS))?;
        if one != first {
            return Err(fail(format!("differs on one thread: {first:016x} against {one:016x}")));
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests;
