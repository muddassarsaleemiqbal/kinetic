//! Work that is worth other threads at some steps and not at others.

use std::time::Instant;

use super::{Place, here, place, wide};

/// How many runs there are between two tries of the slower way.
const RETRY: u32 = 64;

/// How far a run's time moves the way's mean.
const NEWEST: f64 = 0.25;

/// The most a run counts for, over its way's mean: one held up by something else on the machine is no reason to change.
const HELD_UP: f64 = 2.0;

/// Runs a piece of work that comes again and again on the calling thread alone or on every thread ([`wide`]), whichever has been the quicker for it. A
/// small scene's step loses more to waking the threads than they take off it (a sleeping pool answers an empty piece of work in 50 to 170 µs on a cloud machine,
/// and splits a loop at 150 to 300 µs: decisions §1272), and only the clock knows which machine is small for which work. The
/// clock chooses the threads and nothing else: a result never depends on them.
#[derive(Clone, Copy, Debug, Default)]
pub struct Quicker {
    /// How long a run has taken here and on every thread, s: none until tried.
    took: [Option<f64>; 2],
    runs: u32,
}

impl Quicker {
    /// Runs `work` and returns what it returns. In a pool the caller chose it runs there.
    pub fn run<R: Send>(&mut self, work: impl FnOnce() -> R + Send) -> R {
        let on_pool = match place() {
            Place::Chosen(_) => return work(),
            Place::Own => true,
            Place::Outside => false,
        };
        self.runs = self.runs.wrapping_add(1);
        let every = self.on_every();
        let start = Instant::now();
        let out = if every { wide(work) } else { here(on_pool, work) };
        self.note(every, start.elapsed().as_secs_f64());
        out
    }

    /// Whether the next run goes to every thread.
    fn on_every(&self) -> bool {
        match self.took {
            [None, _] => false,
            [_, None] => true,
            [Some(alone), Some(every)] => (every < alone) != self.runs.is_multiple_of(RETRY),
        }
    }

    /// Takes in that a run took `s` seconds: a try of the slower way as it is, for what is known of that way is old.
    fn note(&mut self, every: bool, s: f64) {
        let tried = self.runs.is_multiple_of(RETRY);
        let [alone, all] = &mut self.took;
        let mean = if every { all } else { alone };
        *mean = Some(mean.filter(|_| !tried).map_or(s, |m| m + NEWEST * (s.min(HELD_UP * m) - m)));
    }
}

#[cfg(test)]
mod tests {
    use super::Quicker;

    /// How many of 640 runs go to every thread where they take `every` seconds there and `alone` here, the 300th held up twenty times as long.
    fn runs(q: &mut Quicker, every: f64, alone: f64) -> u32 {
        let mut count = 0;
        for n in 1..=640 {
            q.runs += 1;
            let all = q.on_every();
            count += u32::from(all);
            q.note(all, if all { every } else { alone } * if n == 300 { 20.0 } else { 1.0 });
        }
        count
    }

    /// The way that is quicker is taken but for a try of the other once in 64 runs, ten of 640, and the first of all; a run held up does not turn it, and
    /// where the work changes so that the other way is quicker, the next try finds it.
    #[test]
    fn the_quicker_way_is_taken() {
        let mut q = Quicker::default();
        assert_eq!(runs(&mut q, 3e-4, 1e-3), 640 - 11);
        let after = runs(&mut q, 1e-4, 2e-5);
        assert!((10..=64 + 10).contains(&after), "{after}");
    }
}
