use kn_terrain_soil::SoilKind;
use kn_units::{KilogramsPerCubicMeter, PascalsPerMeter};

use super::*;

fn soil(kind: SoilKind, depth: f64, speed: f64) -> Tool {
    let s = kind.params();
    let density = s.bank_density.value();
    Tool {
        rake: Radians::new(0.5),
        depth: Meters::new(depth),
        slope: Radians::new(0.0),
        width: Meters::new(1.0),
        crescents: true,
        unit_weight: PascalsPerMeter::new(density * 9.81),
        cohesion: s.cohesion,
        friction: s.friction,
        tool_friction: s.steel_friction,
        adhesion: s.adhesion,
        surcharge: Pascals::new(0.0),
        heaped: Newtons::new(0.0),
        density: KilogramsPerCubicMeter::new(density),
        speed: MetersPerSecond::new(speed),
    }
}

/// By hand, a coulter of 0.25 m standing 0.1 m deep in firm clay (28 kPa, 24°, 12° and 6 kPa on steel, 2,000 kg/m³ or so) has a chord of `2 √(0.1 × 0.4) = 0.4` m and a segment of
/// `0.0625 acos 0.6 − 0.15 × 0.2 = 0.02796` m². Its edge's pressure `q` pushes it back over `t d` and up over `t L / 2`, twice as much.
///
/// ASABE D497.5 (2006, Table 1) has a smooth coulter's draft at `(55 + 2.7 S) T` N in fine soil, ± 25 %, `S` in km/h and `T` in cm, and a single gang's at `(124 + 6.4 S) T` N/m,
/// 0.88 of it in medium soil and ± 25 %: blades 0.23 m apart along their shaft.
#[test]
fn a_coulter_and_a_harrows_blade_pull_as_the_standard_has_them() {
    let clay = soil(SoilKind::Clay, 0.1, 8.0 / 3.6);
    let [chord, area] = Disc::COULTER.segment(clay.depth);
    assert!((chord - 0.4).abs() < 1e-12 && (area - 0.027_956).abs() < 1e-5, "{chord} m, {area} m²");
    let coulter = Disc::COULTER.force(&clay, true);
    let thin = Disc { edge: Meters::new(1e-9), ..Disc::COULTER }.force(&clay, true);
    let edge = coulter.along.value() - thin.along.value();
    assert!(((coulter.up.value() - thin.up.value()) / edge - 2.0).abs() < 1e-3 && coulter.square.value() == 0.0);
    let straight = Radians::new(0.0);
    let [rolls, seized] = [true, false].map(|rolling| coulter.draft(straight, rolling).value());
    let measured = (55.0 + 2.7 * 8.0) * 10.0;
    println!(
        "a coulter {rolls:.0} N, seized {seized:.0}, by D497 {measured:.0}; {:.0} N to hold it in",
        coulter.up.value()
    );
    assert!((rolls / measured - 1.0).abs() < 0.25 && seized > 1.2 * rolls);

    let loam = soil(SoilKind::Loam, 0.1, 8.0 / 3.6);
    let blade = Disc::HARROW;
    let draft = blade.force(&loam, false).draft(blade.angle, true).value();
    let measured = 0.88 * (124.0 + 6.4 * 8.0) * 10.0 * 0.23;
    println!("a blade {draft:.0} N, by D497 {measured:.0}");
    assert!((draft / measured - 1.0).abs() < 0.25);
}

/// A blade turned less than its dish needs scrubs its back on the furrow's wall, so it takes more weight to hold it as deep: why a harrow's gangs are set at a wider angle in
/// hard ground. Turned more it pulls harder and pushes harder to its side.
#[test]
fn a_blade_turned_too_little_will_not_go_in() {
    let loam = soil(SoilKind::Loam, 0.1, 8.0 / 3.6);
    let clears = Disc::HARROW.clears(loam.depth).value();
    assert!((clears - libm::asin(0.5 * Disc::HARROW.segment(loam.depth)[0] / 0.6)).abs() < 1e-12);
    let at = |share: f64| {
        let blade = Disc { angle: Radians::new(share * clears), ..Disc::HARROW };
        let f = blade.force(&loam, false);
        [f.up.value(), f.square.value(), f.draft(blade.angle, true).value()]
    };
    let [narrow, clear, wide] = [0.4, 1.0, 1.4].map(at);
    println!("{narrow:.0?} {clear:.0?} {wide:.0?}");
    assert!(narrow[0] > 1.5 * clear[0] && narrow[1] < 0.5 * clear[1]);
    assert!(wide[1] > clear[1] && wide[2] > 1.1 * clear[2]);
}
