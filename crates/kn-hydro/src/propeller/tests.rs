//! HYDW-07 (`docs/design/air-water-hydro.md` §9.1): a B4-70 screw against the published polynomials, its thrust falling
//! past Burrill's back-cavitation limit, and its disc breaking the surface.

use kn_units::{
    KilogramsPerCubicMeter, Meters, MetersPerSecond, MetersPerSecondSquared, Newtons, Pascals, RadiansPerSecond,
};

use super::{
    BSeries, Ducted, Immersion, Working, back_cavitation, jet_speed, kept_near, near_surface, push_left, slipstream,
};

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
}

/// Minsaas's losses by hand: whole from 1.3 radii down, 0.893 162 at one, 0.325 half out of the water, nothing 0.48 of a radius up. A
/// B4-70 at bollard with its shaft at the surface drives its blades in air: a quarter of that, 0.081 25; half a radius down, at a tip
/// speed that makes `2 g h/V²` 0.016 899, `1 − 7/12 (1 − 0.25 − 1.05 × 0.016 899/0.454 739)` of 0.633 434.
#[test]
fn a_screw_near_the_surface_loses_thrust_to_waves_and_air() {
    let (d, g) = (Meters::new(0.6), MetersPerSecondSquared::new(9.80665));
    for (depth, kept) in [(0.4, 1.0), (0.3, 0.893_162), (0.0, 0.325), (-0.15, 0.0)] {
        assert!((near_surface(Meters::new(depth), d) - kept).abs() < 1e-6, "{depth} m");
    }
    let at = |depth: f64, advance: f64| {
        let tip = 0.7 * core::f64::consts::PI * 10.0 * 0.6;
        let working = Working {
            depth: Meters::new(depth),
            diameter: d,
            area_ratio: 0.7,
            advance,
            thrust: 0.454_739,
            speed2: tip * tip,
        };
        kept_near(&working, g)
    };
    assert!((at(0.0, 0.0) - 0.081_25).abs() < 1e-9 && (at(0.0, 0.6) - 0.325).abs() < 1e-9);
    assert!((at(0.15, 0.0) - 0.370_724).abs() < 1e-6, "{}", at(0.15, 0.0));
}

/// A 2 m Ka4-70 of `P/D` 1.0 in its nozzle at 3 rev/s, 30 m down so that it does not cavitate, against the report's table summed apart from this
/// crate: 76.853 kN at bollard, 39.642 kN of it the nozzle's, for 15.186 kN m; 35.898 kN at 3 m/s; astern at 2 rev/s, −20.266 kN. On the same power
/// it pulls a third more than the open B4-70: the merits `(K_T/π)^1.5/K_Q` are 1.313 and 0.816, to the power two thirds.
#[test]
fn a_nozzle_gives_half_the_thrust_at_bollard() {
    let ducted = Ducted { diameter: Meters::new(2.0), pitch_ratio: 1.0 };
    let deep = Immersion { depth: Meters::new(30.0), ..METRE_DOWN };
    let run = |rev: f64, way: f64| {
        let shaft = RadiansPerSecond::new(rev * core::f64::consts::TAU);
        ducted.loads(SEA, shaft, MetersPerSecond::new(way), &deep)
    };
    let (bollard, nozzle) = run(3.0, 0.0);
    assert!(near(bollard.thrust.value(), 76_853.2, 1e-5) && near(nozzle.value(), 39_641.8, 1e-5), "{bollard:?}");
    assert!(near(bollard.torque.value(), 15_186.2, 1e-5) && near(run(3.0, 3.0).0.thrust.value(), 35_898.1, 1e-5));
    assert!(near(run(-2.0, 0.0).0.thrust.value(), -20_265.95, 1e-5), "{:?}", run(-2.0, 0.0));
}

/// 20 kN from a 1.2 m tunnel: `√(T / ρ A)` = 4.153 3 m/s of jet. A hull doing a third of that leaves a bow thruster `e^{−7/9}` = 0.459 of
/// its push and a stern one `e^{−1/3}` = 0.717.
#[test]
fn way_on_takes_a_thrusters_push() {
    let jet = jet_speed(Newtons::new(20_000.0), Meters::new(1.2), SEA);
    assert!((jet.value() - 4.153_3).abs() < 1e-3, "{jet:?}");
    for (forward, left) in [(true, 0.459_426), (false, 0.716_531)] {
        assert!((push_left(jet / 3.0, jet, forward) - left).abs() < 1e-6);
    }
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

/// `C_T*` and `C_Q*` of `screw`, deep enough not to cavitate, at `degrees` of advance angle.
fn star(screw: BSeries, degrees: f64) -> [f64; 2] {
    let d = screw.diameter.value();
    let (s, c) = degrees.to_radians().sin_cos();
    let shaft = RadiansPerSecond::new(core::f64::consts::TAU * c / (0.7 * core::f64::consts::PI * d));
    let deep = Immersion { depth: Meters::new(500.0), ..METRE_DOWN };
    let loads = screw.loads(SEA, shaft, MetersPerSecond::new(s), &deep);
    assert!((loads.kept - 1.0).abs() < 1e-12, "{loads:?}");
    let force = 0.5 * SEA.value() * core::f64::consts::FRAC_PI_4 * d * d;
    [loads.thrust.value() / force, loads.torque.value() / (force * d)]
}

/// The four quadrants of the design's B4-70 and of a three-bladed B3-55 of `P/D` 0.9, by an evaluation of the report's
/// tables apart from this crate: held still in the stream (90°), stopping (150°, turned back while the ship runs on),
/// astern at bollard (180°), driven astern (−150°), held still in water from astern (−90°), turning ahead into it
/// (−10°), and driven by the stream past its own pitch (35°).
#[test]
fn a_screw_in_every_quadrant_reads_as_the_measured_series() {
    let slim = BSeries { diameter: Meters::new(2.0), pitch_ratio: 0.9, area_ratio: 0.55, blades: 3 };
    let cases = [
        (B4_70, 90.0, [-0.771_890, -0.115_528]),
        (B4_70, 150.0, [-0.382_550, -0.058_928]),
        (B4_70, 180.0, [-0.179_190, -0.033_308]),
        (B4_70, -150.0, [0.098_640, 0.013_711]),
        (B4_70, -90.0, [0.695_070, 0.095_688]),
        (B4_70, -10.0, [0.200_131, 0.030_011]),
        (B4_70, 35.0, [-0.128_061, -0.017_360]),
        (slim, 90.0, [-0.591_415, -0.067_431]),
        (slim, 150.0, [-0.321_163, -0.047_758]),
        (slim, 180.0, [-0.132_330, -0.023_604]),
        (slim, -10.0, [0.183_510, 0.022_616]),
        (slim, 35.0, [-0.150_457, -0.018_507]),
    ];
    for (screw, degrees, expected) in cases {
        let got = star(screw, degrees);
        assert!(got.iter().zip(expected).all(|(g, e)| (g - e).abs() < 2e-6), "{degrees}°: {got:?}, not {expected:?}");
    }
    // Astern a screw pulls three quarters of what it pushes ahead, its blades' backs leading.
    let [ahead, astern] = [star(B4_70, 0.0)[0], -star(B4_70, 180.0)[0]];
    assert!((0.72..0.80).contains(&(astern / ahead)), "{ahead} {astern}");
}

/// Round every angle, neither thrust nor torque jumps: a tenth of a degree changes them by no more than the series'
/// own steepest slope does, at the seams with the polynomials as elsewhere.
#[test]
fn thrust_and_torque_never_jump_between_the_quadrants() {
    for screw in [
        B4_70,
        BSeries { pitch_ratio: 1.4, area_ratio: 1.0, blades: 5, ..B4_70 },
        BSeries { pitch_ratio: 0.5, area_ratio: 0.35, blades: 2, ..B4_70 },
    ] {
        let mut last = star(screw, -180.0);
        for step in -1799..=1800 {
            let here = star(screw, f64::from(step) * 0.1);
            let moved = [(here[0] - last[0]).abs(), (here[1] - last[1]).abs()];
            assert!(moved[0] < 0.012 && moved[1] < 0.003, "{screw:?} at {step}: {moved:?}");
            last = here;
        }
    }
}

/// A stopped screw drags in the stream and is turned by it, and one in still water does nothing.
#[test]
fn a_stopped_screw_drags_and_still_water_leaves_it_alone() {
    let stopped = B4_70.loads(SEA, RadiansPerSecond::new(0.0), MetersPerSecond::new(5.0), &METRE_DOWN);
    // By hand: −0.771890 · ½ · 1025 · 25 · π/4 · 0.36 = −2796.3 N.
    assert!((stopped.thrust.value() + 2_796.3).abs() < 0.1 && stopped.torque.value() < 0.0, "{stopped:?}");
    assert!((stopped.advance - 100.0).abs() < 1e-12);
    // At 25 m/s its wake is a cavity: σ = 109,677 / 320,312 = 0.34241, and its blades, loaded to 1.31587 over their
    // projected area, keep 0.879802 · 1.34241 / 1.31587 = 0.89754.
    let fast = B4_70.loads(SEA, RadiansPerSecond::new(0.0), MetersPerSecond::new(25.0), &METRE_DOWN);
    assert!((fast.kept - 0.897_54).abs() < 2e-5, "{fast:?}");
    let still = B4_70.loads(SEA, RadiansPerSecond::new(0.0), MetersPerSecond::new(0.0), &METRE_DOWN);
    assert_eq!((still.thrust.value(), still.torque.value()), (0.0, 0.0));
}
