#![allow(clippy::unwrap_used)]
use super::{exp, ln, ordinary, pow};

/// The numbers next to each other between `a` and `b`, at most a few.
fn steps_apart(a: f64, b: f64) -> u64 {
    a.to_bits().abs_diff(b.to_bits())
}

/// A run of numbers spread over `[0, 1)`.
fn spread() -> impl Iterator<Item = f64> {
    (1..200_000_u32).map(|k| (f64::from(k) * 0.618_033_988_749_894_9).fract())
}

/// `libm`'s are within one of the last place of the true ones and these within 0.6, and 0.96 for `ln` just beside one
/// (found beside 45 and 50 digits, decision §1465), so the two
/// are no more than one number apart, but for a few of 200,000 where `libm`'s own is off.
#[test]
fn they_are_the_library_s_to_the_last_place() {
    let mut off = 0;
    for u in spread() {
        let x = libm::exp(60.0 * u - 30.0);
        let near = 0.5 + u;
        let y = 12.0 * (u * 7.0).fract() - 6.0;
        for (ours, theirs) in [
            (ln(x), libm::log(x)),
            (ln(near), libm::log(near)),
            (exp(y * 9.0), libm::exp(y * 9.0)),
            (pow(x, y), libm::pow(x, y)),
            (pow(near, y), libm::pow(near, y)),
        ] {
            let apart = steps_apart(ours, theirs);
            assert!(apart <= 2, "{ours:e} against {theirs:e} for {x:e}, {near}, {y}");
            off += u32::from(apart == 2);
        }
    }
    assert!(off < 100, "{off} are two apart");
}

/// Steep powers of what is nearly one: what the logarithm is out by is not multiplied up. The exponent is chosen
/// first and the base after it, so that every point stays inside `STEEP` and goes through our own code: picking the
/// base first, as this test once did, left 49,911 of its 50,000 points with an exponent past the guard, and so
/// compared the library with itself.
#[test]
fn steep_powers_are_the_library_s_to_the_last_place() {
    let mut ours = 0_u32;
    for u in spread().take(50_000) {
        let steep = 2.0 + 62.0 * (u * 7.0).fract();
        let y = if u > 0.5 { steep } else { -steep };
        let near = exp((600.0 * u - 300.0) / y);
        if !ordinary(near) || (y * libm::log(near)).abs() > 700.0 {
            continue;
        }
        ours += 1;
        let (got, theirs) = (pow(near, y), libm::pow(near, y));
        assert!(steps_apart(got, theirs) <= 2, "{near} to {y}: {got:e} against {theirs:e}");
    }
    assert!(ours > 40_000, "only {ours} points went through our own code");
}

/// The guard hands a steeper exponent to the library, which is what kept the answer right in the case above.
#[test]
fn an_exponent_past_the_guard_is_the_library_s() {
    for u in spread().take(20_000) {
        let near = 1.0 + (u - 0.5) * 1e-6;
        let y = (600.0 * (u * 7.0).fract() - 300.0) / libm::log(near);
        assert!(y.abs() > 64.0, "{y} is inside the guard");
        assert_eq!(pow(near, y).to_bits(), libm::pow(near, y).to_bits(), "{near} to {y}");
    }
}

/// The whole of what we answer ourselves, where the run above reaches only its middle: `exp` to both ends of its
/// range, `ln` from the least ordinary number to the largest, and `pow` with the exponent up to the guard and the
/// answer up against the range's end. Measured worst over 200,000 points of each: one of the last place, at
/// `exp(699.13)`, `ln(0.6005)`, `32477.11` to `32.10` and `492909.40` to `52.18` (decision §1527).
#[test]
fn the_whole_range_is_the_library_s_to_the_last_place() {
    let mut off = 0_u32;
    for u in spread() {
        let wide = 1400.0 * u - 700.0;
        let base = libm::exp(60.0 * u - 30.0);
        let to_guard = 128.0 * (u * 13.0).fract() - 64.0;
        let steep = 64.0 * (0.5 + 0.5 * (u * 11.0).fract()) * if u > 0.5 { 1.0 } else { -1.0 };
        let against_the_end = libm::exp(699.0 * (0.9 + 0.1 * u) / steep);
        let mut pairs = vec![(exp(wide), libm::exp(wide))];
        for x in [base, f64::MIN_POSITIVE * (1.0 + 1e9 * u), f64::MAX * (0.5 + 0.5 * u)] {
            if ordinary(x) {
                pairs.push((ln(x), libm::log(x)));
            }
        }
        for (b, y) in [(base, to_guard), (against_the_end, steep)] {
            if ordinary(b) && (y * libm::log(b)).abs() <= 700.0 {
                pairs.push((pow(b, y), libm::pow(b, y)));
            }
        }
        for (got, theirs) in pairs {
            let apart = steps_apart(got, theirs);
            assert!(apart <= 2, "{got:e} against {theirs:e} at {u}");
            off += u32::from(apart == 2);
        }
    }
    assert!(off < 100, "{off} are two apart");
}

/// Exact answers are exact, and one's logarithm is nought.
#[test]
fn what_is_exact_is_exact() {
    for k in 0..60_i32 {
        let whole = f64::from(k);
        assert_eq!(pow(2.0, whole), libm::exp2(whole));
        assert_eq!(pow(whole + 1.0, 2.0), (whole + 1.0) * (whole + 1.0));
        assert_eq!(pow((whole + 1.0) * (whole + 1.0), 0.5), whole + 1.0);
        assert_eq!(pow(0.37 + whole, 1.0), 0.37 + whole);
    }
    assert_eq!((ln(1.0), exp(0.0), pow(1.0, 1e300), pow(7.5, 0.0)), (0.0, 1.0, 1.0, 1.0));
}

/// Past what is ordinary the library answers.
#[test]
fn the_ends_are_the_library_s() {
    let odd = [0.0, -0.0, -2.0, 5e-324, 1e-310, f64::MAX, f64::INFINITY, f64::NEG_INFINITY, f64::NAN];
    for x in odd {
        for y in odd.into_iter().chain([1.0, 3.0, -1.5, 1e9]) {
            let (ours, theirs) = (pow(x, y), libm::pow(x, y));
            assert!(
                ours.to_bits() == theirs.to_bits() || ours.is_nan() && theirs.is_nan(),
                "{x} to {y}: {ours} {theirs}"
            );
        }
        for (ours, theirs) in [(ln(x), libm::log(x)), (exp(x), libm::exp(x))] {
            assert!(ours == theirs || ours.is_nan() && theirs.is_nan(), "{x}: {ours} {theirs}");
        }
    }
    assert_eq!((pow(10.0, 400.0), pow(10.0, -400.0), exp(800.0)), (f64::INFINITY, 0.0, f64::INFINITY));
    assert_eq!((exp(-745.0), pow(2.0, -1074.0)), (5e-324, 5e-324));
}
