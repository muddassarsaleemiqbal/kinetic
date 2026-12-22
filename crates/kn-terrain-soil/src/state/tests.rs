//! `terrain.md` §8, case 12 (the mud states at Wong's rows) and the frost step against Stefan's exact solution.

use super::condition::Condition;
use kn_units::{Kelvin, KilogramsPerCubicMeter, Meters, NewtonsPerMeter, Pascals, Radians, Seconds, SquareMeters};

use super::{
    Proctor, compacted, footing_strength, frost_advance, mat_capacity, packed_sinkage, packed_strength, wet_strength,
    wetted,
};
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
    // Its strength has fallen from its own 28 kPa and 24° to the row's 20.69 kPa and 6°.
    let (c, phi) = wet_strength(SoilKind::Clay, 0.88);
    assert!((c.value() - 20_690.0).abs() < 1e-6 && (phi.value().to_degrees() - 6.0).abs() < 1e-9);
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

/// Loosened soil rolled at the pressure that gives Proctor's greatest density reaches it at its optimum moisture and at
/// no other: dry it falls short by a straight line's share, wet it stops where its water fills as much of its pores as at
/// the optimum. The numbers are worked by hand from UFC 3-220-01N's Table 8-3.1: loam of 1,760 kg/m³ at 17 % weighs
/// 2,059.2 with its water; its loose 1,400 hold 46.5 % of water at most.
#[test]
fn soil_packs_best_at_proctors_optimum_and_wet_clay_not_at_all() {
    let rolled = Pascals::new(650e3);
    let at = |kind, saturation, p| compacted(kind, saturation, p).value();
    let full = 999.84 * 1.17 / 1_400.0 - 1.0 / 2.7;
    let best = 0.17 / full;
    assert!((at(SoilKind::Loam, best, rolled) - 2_059.2).abs() < 0.01);
    assert!((at(SoilKind::Loam, 0.0, rolled) - 0.8 * 2_059.2).abs() < 0.01);
    // 25.6 % of water at 0.55: 1 / (1 / 2,699.57 + 0.255,87 / 859.66) = 1,496.8 dry.
    assert!((at(SoilKind::Loam, 0.55, rolled) - 1_496.8 * 1.17).abs() < 0.5, "{}", at(SoilKind::Loam, 0.55, rolled));
    // Clay nearly full of water pumps; half full it packs, short of the bank it was dug from.
    assert_eq!(at(SoilKind::Clay, 0.88, rolled), SoilKind::Clay.params().loose_density.value());
    let half = at(SoilKind::Clay, 0.55, rolled);
    assert!(half > 1_800.0 && half < SoilKind::Clay.params().bank_density.value(), "{half}");
    // Clean sand packs the same dry and wet.
    assert_eq!(at(SoilKind::Sand, 0.0, rolled), at(SoilKind::Sand, 1.0, rolled));
    // A light load packs less, a straight line in the pressure's logarithm; no more than the most past it.
    let part = (at(SoilKind::Loam, best, Pascals::new(65e3)) - 1_400.0) / 659.2;
    assert!((part - 6.5f64.ln() / 65.0f64.ln()).abs() < 1e-9);
    assert_eq!(at(SoilKind::Loam, best, Pascals::new(5e3)), 1_400.0);
    assert!((at(SoilKind::Loam, best, Pascals::new(5e6)) - 2_059.2).abs() < 0.01);
}

/// Fill rolled denser than its bank holds together as the table's compacted soil does; as loose as its bank or looser it
/// keeps its kind's own strength.
#[test]
fn rolled_fill_is_stronger_than_its_bank() {
    let loam = SoilKind::Loam.params();
    let strength = |rho: f64| packed_strength(SoilKind::Loam, KilogramsPerCubicMeter::new(rho));
    assert_eq!(strength(1_500.0), (loam.cohesion, loam.friction));
    let (cohesion, friction) = strength(1_760.0 * 1.17);
    assert!((cohesion.value() - 65e3).abs() < 1e-6 && (friction.value() - 32.0f64.to_radians()).abs() < 1e-12);
    let half = strength(0.5 * (1_750.0 + 1_760.0 * 1.17)).0.value();
    assert!((half - 0.5 * (loam.cohesion.value() + 65e3)).abs() < 1e-6);
}

/// A plate finds fill as loose as it falls a quarter as stiff as the bank, fill at its bank's density as stiff, and fill
/// rolled to Proctor's greatest 3.9 times as stiff (Terzaghi 1955's plates on loose, medium and dense sand), so under one
/// pressure on sand (`n` = 1.1, Wong's dry sand) it sinks 3.5 times as far on the loose and 0.29 on the rolled.
#[test]
fn rolled_fill_bears_a_plate_stiffer_and_loose_fill_softer() {
    let soil = SoilKind::Sand.params();
    let bank = wetted(SoilKind::Sand, 0.0);
    let greatest = Proctor::of(SoilKind::Sand).unwrap().greatest();
    let sinks = |rho| {
        let law = packed_sinkage(SoilKind::Sand, rho, bank);
        let (b, p) = (Meters::new(0.3), Pascals::new(1e5));
        law.sinkage(b, p).value() / bank.sinkage(b, p).value()
    };
    let by = |factor: f64| libm::pow(1.0 / factor, 1.0 / bank.n);
    assert!((sinks(soil.loose_density) - by(0.25)).abs() < 1e-9, "{}", sinks(soil.loose_density));
    assert!((sinks(soil.bank_density) - 1.0).abs() < 1e-9);
    assert!((sinks(greatest) - by(3.9)).abs() < 1e-9, "{}", sinks(greatest));
}

/// Sand as loose as it falls fails under a footing with two thirds of its strength (Terzaghi 1943, local shear): 38° counts
/// as 27.5°, and its `N_γ`, 78 by hand, as 16, so it carries a fifth of what the same sand in its bank does.
#[test]
fn loose_soil_fails_under_a_footing_at_two_thirds_of_its_strength() {
    let soil = SoilKind::Sand.params();
    let phi = Radians::new(38.0_f64.to_radians());
    let own = (Pascals::new(3e3), phi);
    let (c, loose) = footing_strength(SoilKind::Sand, soil.loose_density, own);
    assert!((c.value() - 2e3).abs() < 1e-9 && (loose.value().to_degrees() - 27.51).abs() < 0.01, "{loose:?}");
    let bank = footing_strength(SoilKind::Sand, soil.bank_density, own);
    assert!((bank.1.value() - phi.value()).abs() < 1e-12 && bank.0 == own.0);
    let n = |phi: f64| {
        let q = libm::exp(core::f64::consts::PI * phi.tan()) * (core::f64::consts::FRAC_PI_4 + 0.5 * phi).tan().powi(2);
        2.0 * (q + 1.0) * phi.tan()
    };
    assert!((n(phi.value()) - 78.0).abs() < 0.5 && (n(loose.value()) - 15.6).abs() < 0.5, "{}", n(loose.value()));
}

/// Birch (2016, table 2) slid a clay on metal at 15, 20, 25 and 30 % water: 4, 32, 55 and 100 % of the last one's adhesion, at
/// saturations of 0.38, 0.51, 0.64 and 0.76. Steel sticks to the bank as it sticks to that clay, and slips on the slurry's
/// own friction once the clay under it is weaker than its skin.
#[test]
fn clay_sticks_to_steel_as_its_water_has_it() {
    let own = SoilKind::Clay.params();
    let measured = [(0.38, 0.04), (0.51, 0.32), (0.64, 0.55), (0.76, 1.0)];
    for (s, share) in measured {
        let soil = Condition::wet(s).soil(SoilKind::Clay, Meters::new(0.1));
        let got = soil.adhesion.value() / own.adhesion.value();
        assert!((got - share).abs() < 0.18, "{s}: {got} against {share}");
    }
    let slurry = Condition::wet(1.0).soil(SoilKind::Clay, Meters::new(0.1));
    assert!((slurry.adhesion.value() - 0.3 * own.adhesion.value()).abs() < 1e-6);
    assert_eq!(slurry.steel_friction, slurry.friction.min(own.steel_friction));
    assert_eq!(Condition::default().soil(SoilKind::Clay, Meters::new(0.1)).adhesion, own.adhesion);
}
