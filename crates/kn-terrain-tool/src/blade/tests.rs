use kn_units::{
    Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond, MetersPerSecondSquared, Pascals, PascalsPerMeter,
    Radians, SquareMeters,
};

use super::push::{Pile, blade};
use crate::cutting::{Tool, cut};

fn deg(d: f64) -> Radians {
    Radians::new(d.to_radians())
}

fn edge(delta: f64) -> Tool {
    Tool {
        rake: deg(90.0),
        depth: Meters::new(0.4),
        slope: Radians::new(0.0),
        width: Meters::new(1.0),
        crescents: false,
        unit_weight: PascalsPerMeter::new(18_000.0),
        cohesion: Pascals::new(0.0),
        friction: deg(30.0),
        tool_friction: deg(delta),
        adhesion: Pascals::new(0.0),
        surcharge: Pascals::new(0.0),
        heaped: kn_units::Newtons::new(0.0),
        density: KilogramsPerCubicMeter::new(1800.0),
        speed: MetersPerSecond::new(0.0),
    }
}

/// By hand: a smooth vertical edge 0.4 m deep in cohesionless soil (φ 30°, γ 18 kN/m³) is Rankine's passive case,
/// `γ d² K_p / 2 = 4,320 N` per metre with `K_p = 3`; a 1,000 kg pile (φ 35°, c 1 kPa, 2 m² base) adds
/// `m g tan 35° + c A = 8,869.04 N`; at δ 25° the soil climbing the mouldboard lifts the blade by `tan 25°` of that,
/// 4,135.70 N.
#[test]
fn a_blade_adds_its_piles_sliding_and_the_mouldboards_lift() {
    let pile = Pile {
        mass: Kilograms::new(1000.0),
        base: SquareMeters::new(2.0),
        friction: deg(35.0),
        cohesion: Pascals::new(1000.0),
    };
    let g = MetersPerSecondSquared::new(9.81);
    let smooth = blade(&edge(0.0), &pile, g).unwrap();
    assert!((smooth.push.value() - 8_869.036).abs() < 1e-2, "{smooth:?}");
    assert!((smooth.draft.value() - (4_320.0 + 8_869.036)).abs() < 0.5, "{smooth:?}");
    assert!(smooth.vertical.value().abs() < 1e-6, "{smooth:?}");

    let rough_edge = edge(25.0);
    let rough = blade(&rough_edge, &pile, g).unwrap();
    let alone = cut(&rough_edge).unwrap();
    assert!((rough.draft.value() - alone.draft.value() - 8_869.036).abs() < 1e-2, "{rough:?}");
    assert!((alone.vertical.value() - rough.vertical.value() - 4_135.699).abs() < 1e-2, "{rough:?}");
}
