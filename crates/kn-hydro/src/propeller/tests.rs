//! HYDW-07 (`docs/design/air-water-hydro.md` §9.1): a B4-70 screw against the published polynomials, its thrust falling
//! past Burrill's back-cavitation limit, and its disc breaking the surface.

use kn_units::{
    KilogramsPerCubicMeter, Meters, MetersPerSecond, MetersPerSecondSquared, Newtons, Pascals, RadiansPerSecond,
};

use super::{BSeries, Immersion, back_cavitation, slipstream, submerged_share};

const SEA: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(1025.0);

/// The design's B4-70: four blades, `A_E/A_0` 0.70, `P/D` 1.0, 0.6 m.
const B4_70: BSeries = BSeries { diameter: Meters::new(0.6), pitch_ratio: 1.0, area_ratio: 0.7, blades: 4 };

/// A shaft 1 m deep under the standard atmosphere, water at 1.7 kPa vapour pressure.
const METRE_DOWN: Immersion = Immersion {
    depth: Meters::new(1.0),
    atmosphere: Pascals::new(101_325.0),
    vapour: Pascals::new(1700.0),
    gravity: MetersPerSecondSquared::new(9.80665),
};

fn near(actual: f64, expected: f64, tolerance: f64) -> bool {
    (actual - expected).abs() <= tolerance * expected.abs().max(1e-12)
}

#[test]
fn hydw_07_the_b4_70_matches_the_published_polynomials() {
    // By hand from the published table (Roddy, Hess and Faller 2006, table A1): (J, K_T, K_Q, η₀).
    let points = [
        (0.0, 0.454_739_310_400_000_04, 0.067_538_402_64, 0.0),
        (0.4, 0.314_246_027_614_720_04, 0.049_208_518_451_968, 0.406_545_941_355_198_3),
        (0.8, 0.129_733_238_389_760_03, 0.023_960_427_177_343_993, 0.689_392_923_430_786_3),
    ];
    for (j, kt, kq, eta) in points {
        assert!(near(B4_70.thrust_coefficient(j), kt, 1e-12), "K_T at {j}");
        assert!(near(B4_70.torque_coefficient(j), kq, 1e-12), "K_Q at {j}");
        assert!((B4_70.efficiency(j) - eta).abs() < 1e-12, "η₀ at {j}");
    }
}

#[test]
fn hydw_07_thrust_falls_once_the_screw_passes_burrills_limit() {
    // Carmichael's fit, the notes' own check: σ = 0.4, τ_c = 0.2 gives 8.88 % back cavitation.
    assert!((back_cavitation(0.4, 0.2) - 8.88).abs() < 0.01);
    // At J = 0.4, 1 m down: 10 rev/s is clean (σ 1.19, 2.7 %); 20 rev/s cavitates 25.9 % and keeps 0.742 of its
    // thrust; 25 rev/s, 45.5 %, gives less thrust than 20 rev/s. By hand: 4174.44 N, 12388.57 N, 11051.81 N.
    let run = |rev: f64| {
        let shaft = RadiansPerSecond::new(rev * core::f64::consts::TAU);
        B4_70.loads(SEA, shaft, MetersPerSecond::new(0.4 * rev * 0.6), &METRE_DOWN)
    };
    let (slow, fast, faster) = (run(10.0), run(20.0), run(25.0));
    assert!(near(slow.thrust.value(), 4_174.444_230_833_941, 1e-9), "{slow:?}");
    assert!((slow.kept - 1.0).abs() < 1e-12);
    assert!(near(fast.thrust.value(), 12_388.566_457_519_537, 1e-9), "{fast:?}");
    assert!(near(fast.kept, 0.741_929_091_183_752_4, 1e-9));
    assert!(near(faster.thrust.value(), 11_051.809_210_472_346, 1e-9), "{faster:?}");
    assert!(faster.thrust.value() < fast.thrust.value());
    // Turning astern gives the thrust reversed.
    let astern = B4_70.loads(
        SEA,
        RadiansPerSecond::new(-10.0 * core::f64::consts::TAU),
        MetersPerSecond::new(-2.4),
        &METRE_DOWN,
    );
    assert!(near(astern.thrust.value(), -slow.thrust.value(), 1e-12));
}

#[test]
fn a_disc_half_out_of_the_water_grips_with_half_its_area() {
    let d = Meters::new(0.6);
    assert!((submerged_share(Meters::new(0.0), d) - 0.5).abs() < 1e-12);
    assert!((submerged_share(Meters::new(0.3), d) - 1.0).abs() < 1e-12);
    assert!(submerged_share(Meters::new(-0.3), d).abs() < 1e-12);
    // A quarter of the diameter down: (acos(−½) + ½ · √¾) / π = 0.8045.
    let quarter = (core::f64::consts::FRAC_PI_3 * 2.0 + 0.5 * 0.75_f64.sqrt()) / core::f64::consts::PI;
    assert!((submerged_share(Meters::new(0.15), d) - quarter).abs() < 1e-12);
}

/// The slipstream of a 0.6 m screw giving 10 kN in sea water: at bollard pull `√(2T/(ρ A))` = 8.3073 m/s, narrowed to
/// `R/√2`; at 5 m/s of advance 9.6959 m/s and 0.261162 m. Either way the flow through the disc at the mean speed is
/// the jet's, `A (V_A + V_s)/2 = π r² V_s`, to 1e-12; with no thrust the water passes as it came.
#[test]
fn the_slipstream_keeps_its_flow_and_speeds_the_water_by_momentum_theory() {
    let (diameter, rho) = (Meters::new(0.6), KilogramsPerCubicMeter::new(1025.0));
    let disc = core::f64::consts::FRAC_PI_4 * 0.36;
    for (advance, speed, radius) in [(0.0, 8.307_3, 0.3 / core::f64::consts::SQRT_2), (5.0, 9.695_9, 0.261_162)] {
        let jet = slipstream(Newtons::new(10_000.0), MetersPerSecond::new(advance), diameter, rho);
        let (vs, r) = (jet.speed.value(), jet.radius.value());
        assert!((vs - speed).abs() < 1e-4 && (r - radius).abs() < 1e-5, "{vs} {r}");
        let through = disc * 0.5 * (advance + vs);
        assert!((through - core::f64::consts::PI * r * r * vs).abs() < 1e-12, "{through}");
    }
    let idle = slipstream(Newtons::new(0.0), MetersPerSecond::new(3.0), diameter, rho);
    assert_eq!((idle.speed.value(), idle.radius.value()), (3.0, 0.3));
}
