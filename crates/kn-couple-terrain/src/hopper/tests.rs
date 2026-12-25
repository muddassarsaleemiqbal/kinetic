//! A hopper over its gate against hand figures.

use kn_physics::{BodyDesc, Material, Pose, Settings, Shape};
use kn_terrain_soil::ticks_in;
use kn_units::Kilograms;

use super::*;

/// A 1 m hopper hung still (its body so heavy that the soil is nothing to it) with a 1 m slot `wide`, open, and `kg` of `kind`, `wet`.
fn hung(kind: SoilKind, kg: f64, wide: f64, wet: f64) -> (World, Hopper) {
    let mut w = World::new(Settings::default());
    let size = Shape::cuboid(DVec3::ONE);
    let body = w.add_body(&BodyDesc::dynamic(size, Material::STEEL, Pose::at(DVec3::Y * 3.0))).unwrap();
    let floor = DVec3::Y * -0.5;
    let load = Load::new(body, floor, Meters::new(1.0), Meters::new(1.0)).unwrap();
    let outlet = Outlet { at: floor, long: Meters::new(1.0), wide: Meters::new(wide) };
    let mut hopper = Hopper::new(7, load, outlet);
    let mut soil = Ledger::new();
    assert!(soil.add(kind, ticks_in(Kilograms::new(kg)).unwrap().0));
    assert!(hopper.fill(&mut w, &mut soil, wet));
    hopper.open = 1.0;
    (w, hopper)
}

/// Dry sand through 100 mm: `1.03 · 1690 · √9.81 · 0.0994^1.5` = 171 kg/s, as much from a nearly empty hopper as from a full one, to the last tick.
#[test]
fn dry_sand_runs_at_one_rate_whatever_stands_on_it() {
    let (mut w, mut hopper) = hung(SoilKind::Sand, 1500.0, 0.1, 0.0);
    let start = hopper.load().soil().total();
    let (mut sent, mut rates) = (0_u64, Vec::new());
    for quarter in 0..40 {
        let before = hopper.load().soil().mass().value();
        for _ in 0..60 {
            for commit in hopper.run(&mut w) {
                if let Edit::Launch { ticks, .. } = commit.edit {
                    sent += u64::from(ticks);
                }
            }
        }
        rates.push(4.0 * (before - hopper.load().soil().mass().value()));
        if hopper.load().soil().total() == 0 {
            println!("empty after {quarter} quarters: {rates:?}");
            break;
        }
    }
    assert_eq!(sent, start);
    let by_hand = 1.03 * 1690.0 * 9.806_65_f64.sqrt() * 0.099_44_f64.powf(1.5);
    for rate in rates.iter().take(rates.len() - 1) {
        assert!((rate / by_hand - 1.0).abs() < 0.01, "{rate} {by_hand}");
    }
    assert!((34..=36).contains(&rates.len()));
}

/// Clay at its stickiest holds itself by 0.9 kPa: it hangs over a 0.2 m gate and comes a lump at a time as it is knocked, and runs through 0.45 m by itself; as
/// slurry it runs through both. Damp sand's suction, a third of that, hangs it over no more than 58 mm.
#[test]
fn sticky_soil_hangs_up_over_a_narrow_gate() {
    let (mut w, mut hopper) = hung(SoilKind::Clay, 500.0, 0.2, 0.75);
    let g = MetersPerSecondSquared::new(9.81);
    let over = |h: &Hopper| h.stands_over(g).value();
    println!("stands over {} m", over(&hopper));
    assert!((0.2..0.35).contains(&over(&hopper)));
    for _ in 0..240 {
        assert!(hopper.run(&mut w).is_empty() && hopper.arched());
    }
    let left = hopper.load().soil().mass().value();
    hopper.knock();
    for _ in 0..240 {
        let _ = hopper.run(&mut w);
    }
    // As high as it is wide: 1480 · 0.2² kg.
    let fell = left - hopper.load().soil().mass().value();
    assert!((fell - 59.2).abs() < 0.5 && hopper.arched(), "{fell}");
    let runs = |wide: f64, wet: f64| {
        let (mut w, mut hopper) = hung(SoilKind::Clay, 500.0, wide, wet);
        !hopper.run(&mut w).is_empty()
    };
    assert!(runs(0.45, 0.75) && runs(0.2, 1.0) && runs(0.2, 0.2));
    let (_, damp) = hung(SoilKind::Sand, 500.0, 0.15, 0.4);
    assert!((over(&damp) - 0.058).abs() < 0.001);
    // The walls carry most of what stands over a gate: under a tonne and a half it drags by what 0.2 m of sand weighs, not 0.9.
    let (_, full) = hung(SoilKind::Sand, 1500.0, 0.15, 0.0);
    let drags = full.gate_drags(g).value();
    println!("the gate drags by {drags} N");
    assert!((250.0..900.0).contains(&drags), "{drags}");
}

/// What a blow has loosened over a narrow gate runs with the rest once the gate is opened wide: shut down to the narrow one again, the soil hangs up at
/// once and does not run on for a blow struck long ago.
#[test]
fn a_blow_is_forgotten_once_the_soil_runs_by_itself() {
    let (mut w, mut hopper) = hung(SoilKind::Clay, 1500.0, 0.45, 0.75);
    let narrow = 0.2 / 0.45;
    hopper.open = narrow;
    let _ = hopper.run(&mut w);
    assert!(hopper.arched());
    hopper.knock();
    hopper.open = 1.0;
    assert!(!hopper.run(&mut w).is_empty());
    hopper.open = narrow;
    assert!(hopper.run(&mut w).is_empty() && hopper.arched());
}
