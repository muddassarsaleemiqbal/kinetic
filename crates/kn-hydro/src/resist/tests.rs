//! HYDW-04 (`docs/design/air-water-hydro.md` §9.1): the ITTC friction at the design's figures, and Holtrop & Mennen's
//! wave-making hump on a 12 m hull, against values worked by hand from the published equations.

use kn_units::{
    CubicMeters, KilogramsPerCubicMeter, Meters, MetersPerSecond, MetersPerSecondSquared, PascalSeconds, SquareMeters,
};

use super::{Hull, Water, form_factor, friction_line, viscous, wave_making};

/// Sea water at the design's `ν = 1.188 × 10⁻⁶ m²/s`.
const SEA: Water = Water {
    density: KilogramsPerCubicMeter::new(1025.0),
    viscosity: PascalSeconds::new(1.188e-6 * 1025.0),
    gravity: MetersPerSecondSquared::new(9.81),
};

/// A 12 m displacement hull, 3.6 m beam and 0.8 m draft, block coefficient 0.45 (`C_P` 0.6, `C_M` 0.75), its
/// centre of buoyancy 2 % aft, no immersed transom; the design's 35 m² wetted surface.
const HULL: Hull = Hull {
    length: Meters::new(12.0),
    beam: Meters::new(3.6),
    draft: Meters::new(0.8),
    volume: CubicMeters::new(12.0 * 3.6 * 0.8 * 0.45),
    wetted: SquareMeters::new(35.0),
    prismatic: 0.6,
    midship: 0.75,
    waterplane: 0.75,
    centre: -2.0,
    transom: SquareMeters::new(0.0),
};

/// The speed at Froude number `fn_` on `HULL`.
fn at(fn_: f64) -> MetersPerSecond {
    MetersPerSecond::new(fn_ * kn_math::det::sqrt(9.81 * 12.0))
}

fn near(actual: f64, expected: f64, tolerance: f64) -> bool {
    ((actual - expected) / expected).abs() <= tolerance
}

#[test]
fn hydw_04_the_ittc_line_gives_the_designs_friction_at_6_m_per_s() {
    // Re = 6 × 12 / 1.188e-6 = 6.0606e7; C_F = 0.075 / (log₁₀ Re − 2)² = 0.0022430; R_F = ½ 1025 · 36 · 35 · C_F.
    let reynolds = 6.0 * 12.0 / 1.188e-6;
    assert!(near(reynolds, 6.061e7, 1e-3));
    let cf = friction_line(reynolds);
    assert!(near(cf, 0.002243, 1e-3), "C_F {cf}");
    let rf = viscous(&HULL, &SEA, MetersPerSecond::new(6.0), 1.0, 0.0).value();
    assert!(near(rf, 1448.4, 1e-3), "R_F {rf}");
    assert!(near(rf, 1_448.411_564_286_361, 1e-9));
}

#[test]
fn hydw_04_the_wave_resistance_climbs_the_hump_at_hull_speed() {
    // By hand from Holtrop & Mennen's equations: 1 + k₁ = 1.356015, R_W(Fn 0.40) = 2739.953 N, R_W(0.45) = 7466.389 N.
    assert!(near(form_factor(&HULL), 1.356_015_344_919_455, 1e-9));
    let rw = |fn_: f64| wave_making(&HULL, &SEA, at(fn_)).value();
    let rf = |fn_: f64| viscous(&HULL, &SEA, at(fn_), 1.0, 0.0).value();
    assert!(near(rw(0.40), 2_739.953_095_360_556, 1e-9), "R_W {}", rw(0.40));
    assert!(near(rw(0.45), 7_466.388_778_091_212, 1e-9));
    // Below hull speed the waves cost less than the friction; at it they cost over three times as much.
    assert!(rw(0.25) < rf(0.25));
    assert!(rw(0.40) > 3.0 * rf(0.40));
    // Past Fn 0.40 the wave resistance grows faster than speed to the fourth power: the hump.
    assert!(rw(0.45) / rw(0.40) > (0.45_f64 / 0.40).powi(4));
    // At rest there is none.
    assert!(wave_making(&HULL, &SEA, MetersPerSecond::new(0.0)).value().abs() < 1e-12);
}
