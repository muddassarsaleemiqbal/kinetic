//! Blocks of pairs against what Coulomb's law asks of them.

use kn_math::{DMat3, DQuat, DVec3};

use super::*;

/// `settle` on `pairs` of rows alone, every row's own ellipse in `axes`, and what is left wrong with its answer: how far a pair that
/// sticks slips, and a slider's force is from standing against its slip on its ellipse, m/s.
fn left(m: &[f64], base: &[f64], pairs: &[Pair], start: &[f64]) -> (Vec<f64>, f64) {
    let n = base.len();
    let terms: Vec<Terms> = (0..n)
        .map(|k| {
            let axis = pairs.iter().find_map(|&(i, j, a, b)| if i == k { Some(a) } else { (j == k).then_some(b) });
            let (lo, hi) = axis.map_or((0.0, f64::INFINITY), |a| (-a, a));
            Terms { r: base[k], lo, hi, soft: 0.0 }
        })
        .collect();
    let alone: Vec<f64> = (0..n).map(|k| m[k * n + k]).collect();
    let x = settle((m, base), (&terms, &alone), (pairs, &[]), start);
    let w: Vec<f64> = (0..n).map(|i| base[i] + (0..n).map(|k| m[i * n + k] * x[k]).sum::<f64>()).collect();
    let mut wrong = 0.0_f64;
    for &(i, j, a, b) in pairs {
        let u = [x[i] / a, x[j] / b];
        let g = [a * w[i], b * w[j]];
        assert!(u[0].hypot(u[1]) <= 1.0 + 1e-12);
        let slides = u[0].hypot(u[1]) > 1.0 - 1e-9;
        let size = g[0].hypot(g[1]);
        let off = if slides { (g[0] + size * u[0]).hypot(g[1] + size * u[1]) } else { size };
        wrong = wrong.max(off / a.max(b));
    }
    (x, wrong)
}

/// A plate on two rows of nine feet each, pushed ahead and turned: `M` between two feet is what the plate gives between them, a foot's push
/// ahead and across at the other's place. Eighteen pairs hold three ways of moving, so any force may be traded round them; some slide, and
/// each of those against its own slip.
#[test]
fn a_plate_on_two_rows_of_feet_slides_as_coulomb_has_it() {
    let feet: Vec<[f64; 2]> =
        (0..18_u32).map(|k| [0.4 * (f64::from(k % 9) - 4.0), if k < 9 { -1.2 } else { 1.2 }]).collect();
    // One over its mass and its inertia; the rates it would go on at: ahead, across and turning.
    let (light, turns) = (1.0 / 20_000.0, 1.0 / 40_000.0);
    for (rates, sliding) in [([0.02, 0.0, 0.05], 1..19), ([0.5, 0.1, 0.6], 18..19), ([1e-4, 0.0, 1e-4], 0..1)] {
        // A row's lever on the plate's three ways.
        let lever = |k: usize| {
            let [x, z] = feet[k / 2];
            if k.is_multiple_of(2) { [1.0, 0.0, z] } else { [0.0, 1.0, -x] }
        };
        let mut m = vec![0.0; 36 * 36];
        let mut base = vec![0.0; 36];
        for i in 0..36 {
            let p = lever(i);
            base[i] = p[0] * rates[0] + p[1] * rates[1] + p[2] * rates[2];
            for k in 0..36 {
                let q = lever(k);
                m[i * 36 + k] = light * (p[0] * q[0] + p[1] * q[1]) + turns * p[2] * q[2];
            }
        }
        // The feet at the ends stand lighter.
        let pairs: Vec<Pair> = (0..18)
            .map(|k| {
                let load = [4.0, 9.0, 14.0, 18.0, 20.0, 18.0, 14.0, 9.0, 4.0][k % 9];
                (2 * k, 2 * k + 1, 2.0 * load, 1.6 * load)
            })
            .collect();
        let (x, wrong) = left(&m, &base, &pairs, &vec![0.0; 36]);
        let on = pairs.iter().filter(|&&(i, j, a, b)| (x[i] / a).hypot(x[j] / b) > 1.0 - 1e-9).count();
        println!("{rates:?}: {on} slide, {wrong:.1e} m/s left wrong");
        assert!(wrong < 1e-9 && sliding.contains(&on), "{rates:?}: {on} slide, {wrong}");
    }
}

/// The two rows of `series`' own test, just past the start of a slide, and a third that pushes one of them up.
#[test]
fn a_pair_and_a_row_that_loads_it_settle_together() {
    let m = [1.0, 0.0, 0.2, 0.0, 1.0, 0.0, 0.2, 0.0, 1.0];
    let (x, wrong) = left(&m, &[-1.05, 1e-3, 0.1], &[(0, 1, 1.0, 1.0)], &[0.0; 3]);
    println!("{x:?} {wrong:e}");
    assert!(x[2] == 0.0 && (x[1] + 1e-3 / 1.05).abs() < 1e-8 && wrong < 1e-12, "{x:?} {wrong}");
}

/// By hand: beside a pair that a push of 1 m/s slides, a row that its trees' joints hold already, its diagonal and its rate rounding,
/// is given no impulse (as `fallback.rs`, `a_row_held_already_is_given_nothing`).
#[test]
fn a_row_held_already_is_given_nothing() {
    let m = [0.5, 0.0, 1e-17, 0.0, 0.5, 0.0, 1e-17, 0.0, 1e-33];
    let base = [-1.0, 0.0, 1e-16];
    let of = |most: f64| Terms { r: 0.0, lo: -most, hi: most, soft: 0.0 };
    let terms = [of(1.0), of(1.0), of(f64::INFINITY)];
    let x = settle((&m, &base), (&terms, &[1.0; 3]), (&[(0, 1, 1.0, 1.0)], &[]), &[0.0; 3]);
    assert!((x[0] - 1.0).abs() < 1e-12 && x[1].abs() < 1e-12 && x[2].abs() < 1e-9, "{x:?}");
}

/// A ball's three rows, their inertias 1, 60 and 4,000 about axes that stand askew: all it has against its slip, from nothing and from the
/// wrong side; and no more than holds it where that is less.
#[test]
fn a_balls_friction_stands_against_its_slip() {
    let axes = DMat3::from_quat(DQuat::from_rotation_x(0.7) * DQuat::from_rotation_z(0.4));
    let stiff = axes * DMat3::from_diagonal(DVec3::new(1.0, 60.0, 4000.0)) * axes.transpose();
    let base = DVec3::new(3.0, -40.0, 500.0);
    let terms = [Terms { r: 0.0, lo: 0.0, hi: 0.0, soft: 0.0 }; 3];
    let settled = |most: f64, start: [f64; 3]| {
        let ball = [([0, 1, 2], most)];
        let m = (&stiff.to_cols_array()[..], &base.to_array()[..]);
        DVec3::from_slice(&settle(m, (&terms, &[4e3; 3]), (&[], &ball), &start))
    };
    for start in [[0.0; 3], [0.03, 0.03, 0.03]] {
        let x = settled(0.05, start);
        let slip = base + stiff * x;
        assert!((x.length() - 0.05).abs() < 1e-12 && x.dot(slip) < -(1.0 - 1e-12) * 0.05 * slip.length(), "{x} {slip}");
    }
    assert!((base + stiff * settled(1e4, [0.0; 3])).length() < 1e-8);
}
