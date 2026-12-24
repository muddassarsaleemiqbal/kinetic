//! When a loop is worth splitting among the threads.
//!
//! Between two of a step's loops the pool's threads sleep. On a cloud machine an empty piece of work handed to them takes 50 to 170 µs to come back, and a loop
//! 150 to 300 µs more than its share of the work (decisions §1272). So a small loop runs where it is, and a large one goes in pieces long enough to be worth
//! fetching. The result is the same either way.

/// The work a loop holds before it is split, µs.
const WORTH: usize = 500;

/// The least work one piece of a split loop holds, µs.
const PIECE: usize = 50;

/// The shortest run of a loop of `n` turns, each about `each` µs, that one thread takes, for rayon's `with_min_len`: the whole loop where it holds less
/// than half a millisecond's work.
#[must_use]
pub fn least(n: usize, each: usize) -> usize {
    if n.saturating_mul(each) < WORTH { n.max(1) } else { PIECE.checked_div(each).unwrap_or(1).max(1) }
}

#[cfg(test)]
mod tests {
    use super::least;

    /// By hand: ten turns of 20 µs stay together, a hundred go in pieces of two and a half, whole, and long turns one by one.
    #[test]
    fn small_loops_stay_together() {
        assert_eq!([least(10, 20), least(100, 20), least(0, 20), least(9, 80)], [10, 2, 1, 1]);
    }
}
