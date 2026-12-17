//! The search's tries on a coupled step's equation in one rate, `f(r) = 0` with `f' > 0` (a joint's inertia over the
//! step plus a passive line's fall), each try ending where the line at its rate is zero, `m(r) = r − f(r) / f'(r)`.

use super::Search;

/// The try linearised at `r` on `f`: where its line ends.
fn ended(f: impl Fn(f64) -> f64, slope: impl Fn(f64) -> f64, r: f64) -> f64 {
    r - f(r) / slope(r)
}

/// `atan`'s equation from 2: Newton's method runs away from it, each try turning back past the last (2, −3.54,
/// 13.95, −279.3, ...); the search brackets the root at the second try and finds it to 1e-9 within 40 tries. A sharp
/// kink in a passive line's fall (a relief opening) has the same shape: steep near the root, flat away from it.
#[test]
fn tries_that_turn_back_are_bracketed_and_converge() {
    let f = |x: f64| x.atan();
    let slope = |x: f64| 1.0 / (1.0 + x * x);
    let mut newton = 2.0_f64;
    for _ in 0..3 {
        newton = ended(f, slope, newton);
    }
    assert!(newton.abs() > 100.0, "Newton's method runs away: {newton}");

    let mut search = Search::new(vec![1.0]);
    let mut r: Vec<f64> = vec![2.0];
    let mut tries = 0;
    while r[0].abs() > 1e-9 {
        tries += 1;
        assert!(tries <= 40, "not within 40 tries: at {}", r[0]);
        let m = vec![ended(f, slope, r[0])];
        r = search.next(&r, &m);
    }
}

/// `x + x³` from 1: Newton's tries never turn back (1, 0.5, 0.143, ...), and the search takes them, each at the rate
/// the last ended at, bit for bit.
#[test]
fn tries_that_do_not_turn_back_are_newtons() {
    let f = |x: f64| x + x * x * x;
    let slope = |x: f64| 1.0 + 3.0 * x * x;
    let mut search = Search::new(vec![2.5]);
    let mut r: Vec<f64> = vec![1.0];
    for _ in 0..6 {
        let m = vec![ended(f, slope, r[0])];
        let next = search.next(&r, &m);
        assert_eq!(next[0].to_bits(), m[0].to_bits());
        r = next;
    }
    assert!(r[0].abs() < 1e-12, "converged to {}", r[0]);
}
