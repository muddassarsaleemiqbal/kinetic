use kn_terrain_soil::SoilKind;
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Pascals, PascalsPerMeter, Radians};

use super::tip::tip;
use super::wedge::{Tool, cut, cut_factors};

fn deg(d: f64) -> Radians {
    Radians::new(d.to_radians())
}

fn wall(c: f64, phi: f64, q: f64) -> Tool {
    Tool {
        rake: deg(90.0),
        depth: Meters::new(0.4),
        width: Meters::new(1.0),
        crescents: false,
        unit_weight: PascalsPerMeter::new(18_000.0),
        cohesion: Pascals::new(c),
        friction: deg(phi),
        tool_friction: deg(0.0),
        adhesion: Pascals::new(0.0),
        surcharge: Pascals::new(q),
        heaped: kn_units::Newtons::new(0.0),
        density: KilogramsPerCubicMeter::new(1800.0),
        speed: MetersPerSecond::new(0.0),
    }
}

/// A smooth vertical wall in a two-dimensional cut is Rankine's passive case (Terzaghi 1943; Das 2010, ch. 13):
/// the plane at `45° − φ/2`, `N_γ = K_p / 2`, `N_c = 2 √K_p`, `N_q = K_p` with `K_p = tan²(45° + φ/2)`.
#[test]
fn a_smooth_vertical_wall_is_rankines_passive_case() {
    for phi in [5.0f64, 15.0, 25.0, 30.0, 35.0, 45.0] {
        let tool = wall(10_000.0, phi, 2_000.0);
        let kp = libm::tan((45.0 + phi / 2.0).to_radians()).powi(2);
        let n = cut_factors(&tool, deg(45.0 - phi / 2.0)).unwrap();
        for (got, want) in [(n.gamma, kp / 2.0), (n.cohesion, 2.0 * kp.sqrt()), (n.surcharge, kp)] {
            assert!((got - want).abs() <= 1e-12 * want, "φ {phi}: {got} vs {want}");
        }
        let d = 0.4;
        let want = 18_000.0 * d * d * kp / 2.0 + 10_000.0 * d * 2.0 * kp.sqrt() + 2_000.0 * d * kp;
        let c = cut(&tool).unwrap();
        assert!((c.force.value() - want).abs() <= 1e-8 * want, "φ {phi}: {} vs {want}", c.force.value());
        assert!((c.plane.value() - (45.0 - phi / 2.0).to_radians()).abs() < 1e-4, "φ {phi}");
        // A smooth vertical face: all of P is draft.
        assert!((c.draft.value() - want).abs() <= 1e-8 * want && c.vertical.value().abs() < 1e-9 * want);
    }
}

/// The fixed 32-point search against a 20,000-point scan, over rakes 15–100°, widths 3 cm to 2-D, depths 2–70 cm
/// and frictions and cohesions from dry sand to wet clay (`terrain.md` §8 test 14: within 1e-4).
#[test]
fn the_fast_plane_search_matches_a_dense_scan() {
    let soils = [
        (0.0, 31.0, 20.0, 0.0),
        (5_000.0, 28.0, 15.0, 3_000.0),
        (69_950.0, 20.0, 10.0, 8_000.0),
        (0.0, 38.0, 25.0, 0.0),
        (2_000.0, 4.0, 2.0, 1_000.0),
    ];
    let mut edges = 0;
    let mut cases = 0;
    for (c, phi, delta, ca) in soils {
        for rake in [15.0, 30.0, 45.0, 60.0, 75.0, 90.0, 100.0] {
            for (width, crescents) in [(0.03, true), (0.15, true), (1.0, true), (1.0, false)] {
                for depth in [0.02, 0.2, 0.7] {
                    let tool = Tool {
                        rake: deg(rake),
                        depth: Meters::new(depth),
                        width: Meters::new(width),
                        crescents,
                        unit_weight: PascalsPerMeter::new(17_000.0),
                        cohesion: Pascals::new(c),
                        friction: deg(phi),
                        tool_friction: deg(delta),
                        adhesion: Pascals::new(ca),
                        surcharge: Pascals::new(1_000.0),
                        heaped: kn_units::Newtons::new(0.0),
                        density: KilogramsPerCubicMeter::new(1700.0),
                        speed: MetersPerSecond::new(1.5),
                    };
                    let Some(fast) = cut(&tool) else { continue };
                    let lo = 0.5f64.to_radians();
                    let hi = 89.5f64.to_radians().min((180.0 - rake - delta - phi - 0.5).to_radians());
                    let mut dense = (f64::INFINITY, 0.0);
                    for i in 0..=20_000 {
                        let b = lo + (hi - lo) * f64::from(i) / 20_000.0;
                        if let Some(n) = cut_factors(&tool, Radians::new(b)) {
                            let p = (17_000.0 * depth * depth * n.gamma
                                + c * depth * n.cohesion
                                + 1_000.0 * depth * n.surcharge
                                + ca * depth * n.adhesion
                                + 1700.0 * 2.25 * depth * n.speed)
                                * width;
                            if p < dense.0 {
                                dense = (p, b);
                            }
                        }
                    }
                    let want = dense.0.max(0.0);
                    let got = fast.force.value();
                    assert!(
                        (got - want).abs() <= 1e-4 * want.abs().max(1.0),
                        "{rake}° {width} {depth} c {c}: {got} vs {want}"
                    );
                    if (dense.1 - lo).abs() < 1e-3 || (dense.1 - hi).abs() < 1e-3 {
                        edges += 1;
                    }
                    cases += 1;
                }
            }
        }
    }
    assert!(cases > 300, "{cases}");
    // Low rakes put the minimum on the range's edge: the search must cover those too.
    assert!(edges > 0, "no edge minima among {cases}");
}

#[test]
fn speed_adds_draft_and_rakes_past_100_degrees_are_not_cuts() {
    let mut tool = wall(5_000.0, 28.0, 0.0);
    tool.rake = deg(30.0);
    tool.tool_friction = deg(15.0);
    let slow = cut(&tool).unwrap().draft.value();
    tool.speed = MetersPerSecond::new(2.5);
    let fast = cut(&tool).unwrap().draft.value();
    assert!(fast > slow, "{fast} vs {slow}");
    tool.rake = deg(101.0);
    assert!(cut(&tool).is_none());
}

/// WR-09's other half: a 20 t excavator's bucket, 1.2 m wide with five 100 mm teeth, its face at 45°, 0.3 m deep in
/// `soil`.
fn bucket(soil: SoilKind) -> Tool {
    let p = soil.params();
    Tool {
        rake: deg(45.0),
        depth: Meters::new(0.3),
        width: Meters::new(1.2),
        cohesion: p.cohesion,
        friction: p.friction,
        tool_friction: p.steel_friction,
        adhesion: p.adhesion,
        unit_weight: PascalsPerMeter::new(p.bank_density.value() * 9.81),
        density: p.bank_density,
        ..wall(0.0, 0.0, 0.0)
    }
}

/// The design's 35 to 60 % more on worn teeth (`damage-wear-wear-faults.md` §2.8) is what the bearing of their tips
/// gives in loam and in clay, from 18 mm of radius to 25; sharp ones add 4 %. A dry gravel's own cut is light, with
/// nothing but friction to it, and there a blunt tooth doubles the pull. By hand in loam at 25 mm: the strip bears
/// 214.0 kPa, over 25 mm by 0.5 m, and `1 + tan 15°` of it is draft, `1 − tan 15°` lifts.
#[test]
fn blunt_teeth_pull_harder_and_ride_up() {
    let blunt = |soil, r: f64| tip(&bucket(soil), Meters::new(r), Meters::new(0.5));
    let share = |soil, r: f64| blunt(soil, r)[0].value() / cut(&bucket(soil)).unwrap().draft.value();
    for soil in [SoilKind::Loam, SoilKind::Clay] {
        assert!(share(soil, 0.018) >= 0.35 && share(soil, 0.025) <= 0.6 && share(soil, 0.002) < 0.05, "{soil:?}");
    }
    assert!(share(SoilKind::Gravel, 0.02) > 1.0);
    let [draft, vertical] = blunt(SoilKind::Loam, 0.025).map(kn_units::Newtons::value);
    let steel = libm::tan(15f64.to_radians());
    let bears = draft / (1.0 + steel) / (0.025 * 0.5);
    assert!((bears - 214_021.0).abs() < 50.0, "{bears} Pa");
    assert!((vertical + draft * (1.0 - steel) / (1.0 + steel)).abs() < 1e-9 * draft);
    let whole =
        cut(&bucket(SoilKind::Loam)).unwrap().with_tip(&bucket(SoilKind::Loam), Meters::new(0.025), Meters::new(0.5));
    assert!(
        (whole.draft.value() / cut(&bucket(SoilKind::Loam)).unwrap().draft.value()
            - 1.0
            - share(SoilKind::Loam, 0.025))
        .abs()
            < 1e-12
    );
}
