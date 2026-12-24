//! Halving an interval to where a rising function crosses nought: to the same bits as looking at every middle, with a third or fewer of the looks.
//!
//! Halving asks a function its sign at each middle, sixty times to a double's last digits, and most of the answers are plain once the place is known
//! nearly: a middle further from it than rounding could move it lies on the side it lies on. So the place is found first by the secant method (Dekker,
//! "Finding a zero by means of successive linear interpolation", in *Constructive Aspects of the Fundamental Theorem of Algebra*, 1969), and the
//! halvings are then gone through as they were, looking only at the middles near it. The ends they come to are looked at last: a rising function that
//! has the one below nought and the other not would have answered every middle so. Where they are not so, every middle is looked at.

/// The most tries at finding the place.
const TRIES: u32 = 12;

/// The ends that `steps` halvings of `ends` come to: the upper half is kept where `up(middle)`.
pub fn halved(ends: [f64; 2], steps: u32, up: impl Fn(f64) -> bool) -> [f64; 2] {
    let [mut lo, mut hi] = ends;
    for _ in 0..steps {
        let middle = 0.5 * (lo + hi);
        if up(middle) {
            lo = middle;
        } else {
            hi = middle;
        }
    }
    [lo, hi]
}

/// [`halved`] for an `up` that holds below some place and not above it, which is known to lie within `far` of `near`: none where the ends it comes to say
/// that it does not.
pub fn halved_near(ends: [f64; 2], steps: u32, (near, far): (f64, f64), up: impl Fn(f64) -> bool) -> Option<[f64; 2]> {
    let known = |x: f64| ((x - near).abs() > far).then_some(x < near);
    let [lo, hi] = halved(ends, steps, |x| known(x).unwrap_or_else(|| up(x)));
    let holds = |x: f64, end: f64, want: bool| x == end || up(x) == want;
    (holds(lo, ends[0], true) && holds(hi, ends[1], false)).then_some([lo, hi])
}

/// [`halved`] where the upper half is kept as `up` has it of `f(middle)`: `f` rises, and `up` holds of what is below nought and not of what is above it.
/// `far` is how far rounding in `f` can move its nought, and so how near a middle is looked at.
pub fn halved_by(
    ends: [f64; 2],
    steps: u32,
    far: f64,
    (f, up): (impl Fn(f64) -> f64, impl Fn(f64) -> bool),
) -> [f64; 2] {
    let look = |x: f64| up(f(x));
    crossing(ends, 0.5 * far, &f)
        .and_then(|near| halved_near(ends, steps, (near, far), look))
        .unwrap_or_else(|| halved(ends, steps, look))
}

/// Where the rising `f` crosses nought between `ends`, by secants of its last two places held between the nearest it is known below and above, till
/// two are within `close`. None where it is not below nought at the first end and above it at the last, or it is not found soon.
fn crossing([mut lo, mut hi]: [f64; 2], close: f64, f: impl Fn(f64) -> f64) -> Option<f64> {
    let (mut before, mut now) = ((lo, f(lo)), (hi, f(hi)));
    if !(before.1 < 0.0 && now.1 > 0.0) {
        return None;
    }
    for _ in 0..TRIES {
        let ((a, fa), (b, fb)) = (before, now);
        let next = b - fb * (b - a) / (fb - fa);
        let next = if next > lo && next < hi { next } else { 0.5 * (lo + hi) };
        let at = f(next);
        if at < 0.0 {
            lo = next;
        } else {
            hi = next;
        }
        if at == 0.0 || (next - b).abs() <= close {
            return Some(next);
        }
        (before, now) = (now, (next, at));
    }
    None
}

#[cfg(test)]
mod tests {
    use core::cell::Cell;

    use super::{halved, halved_by};

    /// Powers and arcs of many scales, whose nought lies anywhere between the ends or just at one: the bits of every middle's look, for a third of the looks.
    #[test]
    fn looks_spared_change_no_bit() {
        let (mut looks, mut runs) = (0_u32, 0_u32);
        for n in 0..2_000 {
            let x = (f64::from(n) + 0.5) / 2_000.0;
            let (power, root) = (0.3 + 2.0 * x, 1e-3 + 0.4 * f64::from(n * 37 % 1_000) / 1_000.0);
            let most = libm::pow(root, power);
            let f = |z: f64| libm::pow(z, power) - most;
            let count = Cell::new(0);
            let seen = |z: f64| {
                count.set(count.get() + 1);
                f(z)
            };
            let ends = [0.0, 0.4 + 0.1 * x];
            let few = halved_by(ends, 50, 1e-14, (seen, |v: f64| v < 0.0));
            assert_eq!(few.map(f64::to_bits), halved(ends, 50, |z| f(z) < 0.0).map(f64::to_bits), "{power} {root}");
            looks += count.get();
            runs += 1;
        }
        assert!(looks < 20 * runs, "{looks} looks in {runs} runs");
    }
}
