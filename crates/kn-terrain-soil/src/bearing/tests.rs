//! `terrain.md` §8, cases 6 and 11: the factors against Vesić's published table (as Das 2010 tabulates them, to the
//! table's two decimals) and the capacity against a hand calculation.

use kn_units::{Meters, Pascals, PascalsPerMeter, Radians};

use super::{Footing, capacity, factors, local_shear};

fn deg(d: f64) -> Radians {
    Radians::new(d.to_radians())
}

#[test]
fn the_factors_match_vesics_table() {
    for (phi, n_c, n_q, n_g) in
        [(0.0, 5.14, 1.00, 0.00), (20.0, 14.83, 6.40, 5.39), (30.0, 30.14, 18.40, 22.40), (40.0, 75.31, 64.20, 109.41)]
    {
        let f = factors(deg(phi));
        assert!((f.n_c - n_c).abs() <= 0.005, "N_c at {phi}°: {}", f.n_c);
        assert!((f.n_q - n_q).abs() <= 0.005, "N_q at {phi}°: {}", f.n_q);
        assert!((f.n_gamma - n_g).abs() <= 0.005, "N_γ at {phi}°: {}", f.n_gamma);
    }
}

#[test]
fn a_square_pad_on_firm_clay_bears_its_hand_calculation() {
    // A 0.6 m square pad at 0.1 m in c = 28 kPa, φ = 24°, γ = 2000 · 9.80665 N/m³. By hand (Vesić factors at 24°:
    // N_c 19.32, N_q 9.60, N_γ 9.44; square: s_c 1.497, s_q 1.445, s_γ 0.6): q_u = 28,000 · 19.324 · 1.497 +
    // 19,613.3 · 0.1 · 9.603 · 1.445 + ½ · 19,613.3 · 0.6 · 9.442 · 0.6 = 809,957 + 27,221 + 33,331 = 870,509 Pa.
    let pad = Footing::new(Meters::new(0.6), Meters::new(0.6));
    let q = capacity(&pad, Meters::new(0.1), Pascals::new(28_000.0), deg(24.0), PascalsPerMeter::new(19_613.3));
    let f = factors(deg(24.0));
    let t = 24f64.to_radians().tan();
    let hand = 28_000.0 * f.n_c * (1.0 + f.n_q / f.n_c)
        + 19_613.3 * 0.1 * f.n_q * (1.0 + t)
        + 0.5 * 19_613.3 * 0.6 * f.n_gamma * 0.6;
    assert!((q.value() - hand).abs() < 1e-9 * hand);
    assert!((q.value() - 870_509.0).abs() < 0.001 * 870_509.0, "{}", q.value());
    let (c, phi) = local_shear(Pascals::new(28_000.0), deg(24.0));
    assert!((c.value() - 18_666.666_666_666_668).abs() < 1e-9);
    assert!((phi.value().tan() - 2.0 / 3.0 * t).abs() < 1e-15);
}
