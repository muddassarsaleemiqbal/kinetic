//! Playing a bench without a plan: keys in an order nobody chose, one on top of another, as a person's hands and a child's do.
//!
//! [`crate::played`] presses each key by itself and says which one breaks a bench; this finds what only several of them do
//! together. The keys come from a seed and the bench's name, so that a run can be had again. Nothing is drawn (the game's
//! `--blind`), so a bench takes hundreds of presses in the time a film of one key takes.

use kn_agent::{Bench, Command};

use crate::film::{key, press, wait};
use crate::played::KEYS;

/// The keys beside [`KEYS`]: the ones a player flies, holds and rebuilds with, and the next station's.
const MORE: [&str; 10] = ["Tab", "Tab", "Tab", "KeyR", "KeyW", "KeyA", "KeyS", "KeyD", "Space", "Slash"];
/// How long a key is down and how long until the next, in frames: mostly a tap, now and then a long push.
const DOWN: [u32; 4] = [2, 2, 2, 20];
const AFTER: [u32; 4] = [1, 3, 10, 30];

/// The presses of one bench, one after another.
#[derive(Clone, Debug)]
pub struct Mash {
    state: u64,
    keys: Vec<&'static str>,
}

impl Mash {
    /// Those of `bench` from `seed`, without the keys that open one of the lab's `benches`.
    #[must_use]
    pub fn new(bench: &Bench, benches: &[Bench], seed: u64) -> Self {
        let opens =
            |code: &str| benches.iter().any(|b| b.lab == bench.lab && b.keys.first().is_some_and(|k| k == code));
        // FNV-1a over the name, so that every bench has an order of its own.
        let name = bench.lab.bytes().chain(bench.name.bytes());
        let state = name.fold(0xcbf2_9ce4_8422_2325 ^ seed, |h, b| (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3));
        Self { state: state | 1, keys: KEYS.into_iter().chain(MORE).filter(|k| !opens(k)).collect() }
    }

    /// One of `from`, by the next number (Marsaglia's xorshift).
    fn pick<T: Copy>(&mut self, from: &[T]) -> Option<T> {
        self.state ^= self.state << 13;
        self.state ^= self.state >> 7;
        self.state ^= self.state << 17;
        let n = u64::try_from(from.len()).ok().filter(|n| *n > 0)?;
        from.get(usize::try_from((self.state >> 8) % n).ok()?).copied()
    }
}

impl Iterator for Mash {
    type Item = (&'static str, Command);

    fn next(&mut self) -> Option<Self::Item> {
        let code = self.keys.clone();
        let code = self.pick(&code)?;
        let (down, after) = (self.pick(&DOWN)?, self.pick(&AFTER)?);
        let mut steps = vec![key(code, true), wait(down), key(code, false), wait(after)];
        // A bench held is let go again: held, it would take the rest of the keys and do nothing.
        if code == "Space" {
            steps.extend(press(code));
        }
        Some((code, Command::Together { steps }))
    }
}
