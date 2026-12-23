use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Pascals, PascalsPerMeter, Radians};

use super::shank::{lateral_factors, rip};
use crate::cutting::{Tool, cut};

fn deg(d: f64) -> Radians {
    Radians::new(d.to_radians())
}

/// A tine `width` wide at `depth` and rake `rake`° in a firm clay (c 20 kPa, φ 20°, γ 18 kN/m³, δ 15°), slow.
fn tine(width: f64, depth: f64, rake: f64) -> Tool {
    Tool {
        rake: deg(rake),
        depth: Meters::new(depth),
        slope: Radians::new(0.0),
        width: Meters::new(width),
        crescents: true,
        unit_weight: PascalsPerMeter::new(18_000.0),
        cohesion: Pascals::new(20_000.0),
        friction: deg(20.0),
        tool_friction: deg(15.0),
        adhesion: Pascals::new(0.0),
        surcharge: Pascals::new(0.0),
        heaped: kn_units::Newtons::new(0.0),
        density: KilogramsPerCubicMeter::new(1800.0),
        speed: MetersPerSecond::new(0.5),
    }
}

/// By hand from Meyerhof's deep factors with `η = 90°`: without friction `N'_q = 1` and `N'_c = 1 + 5π/2 = 8.8540`
/// (Broms's `9 c` for a long pile in clay); at 30°, `θ = 5π/4 − π/12`, `N'_q = 1.5 e^(2θ tan 30°) / 1.25 = 82.6422`
/// and `N'_c = (N'_q − 1) cot 30° = 141.4084`.
#[test]
fn the_lateral_factors_are_meyerhofs_deep_ones() {
    let (nc, nq) = lateral_factors(Radians::new(0.0));
    assert!((nc - 8.853_981_6).abs() < 1e-6 && (nq - 1.0).abs() < 1e-12, "{nc} {nq}");
    let (nc, nq) = lateral_factors(deg(30.0));
    assert!((nq - 82.642_169).abs() < 1e-5 && (nc - 141.408_385).abs() < 1e-5, "{nc} {nq}");
    // Just above zero friction the factor runs on from its limit.
    let (nc, _) = lateral_factors(deg(1e-3));
    assert!((nc - 8.854_622).abs() < 1e-5, "{nc}");
}

/// A broad, shallow tine (0.3 m wide, 0.15 m deep) fails as a crescent all the way down: the critical depth is its
/// depth and its forces are the crescent's cut.
#[test]
fn a_broad_shallow_tine_fails_as_a_crescent() {
    let t = tine(0.3, 0.15, 70.0);
    let r = rip(&t).unwrap();
    let c = cut(&t).unwrap();
    assert_eq!((r.critical, r.draft, r.vertical, r.lateral.value()), (t.depth, c.draft, c.vertical, 0.0));
}

/// A narrow, deep shank (0.08 m wide, 0.6 m deep, upright) fails as a crescent only above a critical depth: the
/// draft there is the crescent's cut to it plus Godwin and Spoor's `Q` below it, worked here by hand, and it is the
/// least of every split, so less than failing as one crescent all the way down.
#[test]
fn a_narrow_deep_shank_splits_at_its_least_draft() {
    let t = tine(0.08, 0.6, 90.0);
    let r = rip(&t).unwrap();
    let dc = r.critical.value();
    assert!(dc > 0.05 && dc < 0.55, "{r:?}");
    let (nc, nq) = lateral_factors(deg(20.0));
    let k0 = 1.0 - deg(20.0).value().sin();
    let q = 0.08 * 20_000.0 * nc * (0.6 - dc) + 0.5 * k0 * 18_000.0 * 0.08 * nq * (0.36 - dc * dc);
    let upper = cut(&Tool { depth: Meters::new(dc), ..t }).unwrap();
    assert!((r.lateral.value() - q).abs() < 1e-9 * q, "{r:?} {q}");
    assert!((r.draft.value() - upper.draft.value() - q).abs() < 1e-9 * q, "{r:?}");
    assert_eq!(r.vertical, upper.vertical);
    let split = |d: f64| {
        let lower = 0.08 * 20_000.0 * nc * (0.6 - d) + 0.5 * k0 * 18_000.0 * 0.08 * nq * (0.36 - d * d);
        cut(&Tool { depth: Meters::new(d), ..t }).unwrap().draft.value() + lower
    };
    for d in (1..=120).map(|i| f64::from(i) * 0.005) {
        assert!(r.draft.value() <= split(d) * (1.0 + 1e-6), "split at {d}: {} against {}", split(d), r.draft.value());
    }
    assert!(r.draft.value() < cut(&t).unwrap().draft.value());
}
