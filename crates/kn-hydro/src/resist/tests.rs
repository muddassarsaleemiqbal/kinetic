//! HYDW-04 (`docs/design/air-water-hydro.md` §9.1): the ITTC friction at the design's figures, and Holtrop & Mennen's
//! wave-making hump on a 12 m hull, against values worked by hand from the published equations.

use kn_units::{
    CubicMeters, KilogramsPerCubicMeter, Meters, MetersPerSecond, MetersPerSecondSquared, PascalSeconds, SquareMeters,
};

use super::{
    Fouling, Hull, Water, allowance, behind, form_factor, friction_line, resistance, transom, viscous, wave_making,
};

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
    // By hand from Holtrop & Mennen's equations: 1 + k₁ = 1.356015, R_W(Fn 0.40) = 2739.953 N, R_W(0.45) = 5166.878 N,
    // a third of the way from it to the 1984 fit's 10 020.729 N at 0.55.
    assert!(near(form_factor(&HULL), 1.356_015_344_919_455, 1e-9));
    let rw = |fn_: f64| wave_making(&HULL, &SEA, at(fn_)).value();
    let rf = |fn_: f64| viscous(&HULL, &SEA, at(fn_), 1.0, 0.0).value();
    assert!(near(rw(0.40), 2_739.953_095_360_556, 1e-9), "R_W {}", rw(0.40));
    assert!(near(rw(0.55), 10_020.729_168_534_004, 1e-9) && near(rw(0.45), 5_166.878_453_085_039, 1e-9));
    // Driven over its hump it pays a tenth of its weight, 16.27 kN at Fn 1, not all of it.
    assert!(near(rw(1.0), 16_272.986_988_310_513, 1e-9));
    // Below hull speed the waves cost less than the friction; at it they cost over three times as much.
    assert!(rw(0.25) < rf(0.25));
    assert!(rw(0.40) > 3.0 * rf(0.40));
    // Past Fn 0.40 the wave resistance grows faster than speed to the fourth power: the hump.
    assert!(rw(0.45) / rw(0.40) > (0.45_f64 / 0.40).powi(4));
    // At rest there is none.
    assert!(wave_making(&HULL, &SEA, MetersPerSecond::new(0.0)).value().abs() < 1e-12);
}

/// A box barge, 24 by 7 by 1.7 m, has no run at all and lies far outside the regression's hulls: read at their edge its form
/// factor stays a full hull's (under 2), and all it resists at 4 m/s, less than a flat plate its midship's size held square.
/// Its transom, 2 m² under a 3 m beam, by hand: `Fn_T` = 3/√(2 · 9.81 · 0.3810) = 1.0973, `c₆` = 0.15611, 1,440.1 N at 3 m/s.
#[test]
fn a_box_is_read_at_the_edge_of_the_regressions_hulls() {
    let boxy = Hull {
        length: Meters::new(24.0),
        beam: Meters::new(7.0),
        draft: Meters::new(1.7),
        volume: CubicMeters::new(24.0 * 7.0 * 1.7),
        wetted: SquareMeters::new(24.0 * 7.0 + 2.0 * 31.0 * 1.7),
        prismatic: 1.0,
        midship: 1.0,
        waterplane: 1.0,
        centre: 0.0,
        transom: SquareMeters::new(11.9),
    };
    let form = form_factor(&boxy);
    let all = resistance(&boxy, &SEA, MetersPerSecond::new(4.0)).value();
    let plate = 0.5 * 1025.0 * 16.0 * 1.17 * 11.9;
    println!("form factor {form}, {all} N against a plate's {plate}");
    assert!((1.0..2.0).contains(&form) && all < plate, "form factor {form}, {all} N against a plate's {plate}");
    let stern = Hull { beam: Meters::new(3.0), transom: SquareMeters::new(2.0), ..HULL };
    let drag = transom(&stern, &SEA, MetersPerSecond::new(3.0)).value();
    assert!(near(drag, 1_440.1, 1e-3), "{drag}");
}

/// A twin-screw ship of 50 × 12 × 3.2 m and 900 m³, its screws 3.231 m across, at 25 knots, by hand: the deduction 0.054 060, and on a smooth
/// bottom `C_V` = 1.296 99 × 0.001 654 62 and a wake fraction of 0.035 216, to which an allowance of 0.000 64 adds `10 ΔC C_B`, 0.003.
/// One screw at an open stern: 0.050 685 and 0.1. Going astern it meets water untouched.
#[test]
fn a_screw_works_in_its_hulls_wake() {
    let ship = Hull {
        length: Meters::new(50.0),
        beam: Meters::new(12.0),
        draft: Meters::new(3.2),
        volume: CubicMeters::new(900.0),
        wetted: SquareMeters::new(584.9),
        prismatic: 900.0 / (0.78 * 12.0 * 3.2 * 50.0),
        midship: 0.78,
        waterplane: 0.8,
        centre: -4.5,
        transom: SquareMeters::new(10.0),
    };
    let sea = Water { viscosity: PascalSeconds::new(1.22e-3), ..SEA };
    let (speed, size) = (MetersPerSecond::new(12.86), Meters::new(3.231));
    let twin = behind(&ship, &sea, speed, (2, size), 0.0);
    assert!((twin.deduction - 0.054_060).abs() < 1e-6 && (twin.wake - 0.035_216).abs() < 1e-5, "{twin:?}");
    let rough = behind(&ship, &sea, speed, (2, size), 0.000_64);
    assert!((rough.wake - twin.wake - 0.003).abs() < 1e-9, "{rough:?}");
    let single = behind(&ship, &sea, speed, (1, size), 0.0);
    assert!((single.wake - 0.050_685).abs() < 1e-5 && single.deduction == 0.1, "{single:?}");
    let (ahead, astern) = (single.inflow(speed).value(), single.inflow(-speed).value());
    assert!((ahead - 12.86 * (1.0 - single.wake)).abs() < 1e-12 && astern == -12.86);
    // Weed a millimetre high: Schlichting's (1.89 + 1.62 log₁₀ 50 000)^−2.5 = 0.003 592 73 over the smooth line's 0.001 654 62.
    let weed = allowance(&ship, &sea, speed, Fouling::Weed.sand());
    assert!(
        (weed - 0.001_938_11).abs() < 1e-7 && allowance(&ship, &sea, speed, Fouling::Smooth.sand()) == 0.0,
        "{weed}"
    );
}

/// A plate 1.8 m long that draws 1 cm meets less than a thousandth of its weight in waves at a crawl, not waves without end
/// (`docs/decisions.md` §1362).
#[test]
fn a_flat_hull_at_a_crawl_makes_no_waves() {
    let plate = Hull {
        length: Meters::new(1.84),
        beam: Meters::new(0.26),
        draft: Meters::new(0.01),
        volume: CubicMeters::new(1.84 * 0.26 * 0.01),
        wetted: SquareMeters::new(0.5),
        prismatic: 0.93,
        midship: 1.0,
        waterplane: 0.93,
        centre: 0.0,
        transom: SquareMeters::new(0.0),
    };
    let weight = plate.volume.value() * SEA.density.value() * SEA.gravity.value();
    for speed in [1e-6, 3e-3, 0.05, 0.2] {
        let waves = wave_making(&plate, &SEA, MetersPerSecond::new(speed)).value();
        assert!((0.0..1e-3 * weight).contains(&waves), "{waves} N at {speed} m/s");
    }
}
