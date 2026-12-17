//! `terrain.md` §8, case 12 (the mud states at Wong's rows) and the frost step against Stefan's exact solution.

use kn_units::{Kelvin, Meters, NewtonsPerMeter, Seconds, SquareMeters};

use super::{frost_advance, mat_capacity, wetted};
use crate::{SoilKind, TABLE_2_3};

fn row(name: &str, moisture: &str) -> crate::Bekker {
    TABLE_2_3.iter().find(|r| r.name == name && r.moisture == moisture).map(|r| r.sinkage).unwrap()
}

#[test]
fn wet_clay_and_loam_reach_wongs_wet_rows() {
    // At the reference state the soil is its own; at the wet anchor its moduli have fallen by Wong's own ratios.
    let clay = SoilKind::Clay.params().sinkage;
    assert_eq!(wetted(SoilKind::Clay, 0.55), clay);
    assert_eq!(wetted(SoilKind::Clay, 0.20), clay);
    let wet = wetted(SoilKind::Clay, 0.88);
    let (dry40, wet40) = (row("Heavy clay", "25 %"), row("Heavy clay", "40 %"));
    assert!((wet.k_phi / clay.k_phi - wet40.k_phi / dry40.k_phi).abs() < 1e-12);
    assert!((wet.k_c / clay.k_c - wet40.k_c / dry40.k_c).abs() < 1e-12);
    assert!((wet.n - wet40.n).abs() < 1e-12);
    // Loam's reference state is Wong's 15 % row, so at 22 % it is Wong's 22 % row (to the reference's rounding).
    let loam = wetted(SoilKind::Loam, 0.65);
    let l22 = row("Sandy loam", "22 %");
    assert!((loam.k_phi - l22.k_phi).abs() < 1e-3 * l22.k_phi);
    assert!((loam.k_c - l22.k_c).abs() < 1e-3 * l22.k_c);
    assert!((loam.n - l22.n).abs() < 1e-12);
    // Halfway, the moduli are the geometric mean: 1515.04 and 43.12 kN give 255.6 kN.
    let half = wetted(SoilKind::Loam, 0.50);
    assert!((half.k_phi - SoilKind::Loam.params().sinkage.k_phi * (43.12f64 / 1515.04).sqrt()).abs() < 1e-6);
    // A kind with no published moisture rows keeps its sinkage.
    assert_eq!(wetted(SoilKind::Sand, 0.9), SoilKind::Sand.params().sinkage);
}

#[test]
fn frost_follows_stefans_exact_solution() {
    // k = 1.5 W/(m·K), 10 K of frost, θ_w = 0.3: a = k ΔT / (L ρ θ) = 1.499,27e-7 m²/s. From 2 cm over 10 hours:
    // z = √(0.02² + 2 a t) = 0.105,805 m. The step form is Euler on dz/dt = a / z; at 36 s steps it is within 0.1 %.
    let air = Kelvin::new(263.15).unwrap();
    let mut z = Meters::new(0.02);
    for _ in 0..1000 {
        z = frost_advance(z, air, 1.5, 0.3, Seconds::new(36.0));
    }
    assert!((z.value() - 0.105_805_064_689_315_33).abs() < 1e-3 * 0.1058, "{}", z.value());
    // One hour at 10 cm: 1.5 · 10 · 3600 / (333,550 · 999.84 · 0.3 · 0.1) = 5.397 mm.
    let one = frost_advance(Meters::new(0.1), air, 1.5, 0.3, Seconds::new(3600.0)).value() - 0.1;
    assert!((one - 0.005_397_355_856_955_102).abs() < 1e-12);
    // Above freezing the depth stays.
    let warm = Kelvin::new(275.0).unwrap();
    assert!((frost_advance(Meters::new(0.1), warm, 1.5, 0.3, Seconds::new(3600.0)).value() - 0.1).abs() < 1e-300);
}

#[test]
fn a_peat_mat_bears_its_edge_strength_over_its_area() {
    // A 0.5 × 2 m track patch, m_m = 4 kN/m: 4000 · 5 / 1 = 20 kPa.
    let p = mat_capacity(NewtonsPerMeter::new(4_000.0), Meters::new(5.0), SquareMeters::new(1.0));
    assert!((p.value() - 20_000.0).abs() < 1e-9);
}
