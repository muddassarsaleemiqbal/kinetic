#![allow(clippy::unwrap_used)]
use super::{exp, ln, pow};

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

/// Steep powers of what is nearly one: what the logarithm is out by is not multiplied up.
#[test]
fn steep_powers_are_the_library_s_to_the_last_place() {
    for (k, u) in (1_u32..).zip(spread().take(50_000)) {
        let near = 1.0 + (u - 0.5) * libm::exp(-0.000_6 * f64::from(k));
        let y = (600.0 * (u * 7.0).fract() - 300.0) / libm::log(near);
        let (ours, theirs) = (pow(near, y), libm::pow(near, y));
        assert!(steps_apart(ours, theirs) <= 2, "{near} to {y}: {ours:e} against {theirs:e}");
    }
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
