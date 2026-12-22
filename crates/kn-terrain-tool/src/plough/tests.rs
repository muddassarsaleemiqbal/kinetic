use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Pascals, PascalsPerMeter, Radians};

use super::body::{PloughBody, plough};
use crate::cutting::{Tool, cut};

fn deg(d: f64) -> Radians {
    Radians::new(d.to_radians())
}

fn body(speed: f64) -> PloughBody {
    PloughBody {
        share: Tool {
            rake: deg(25.0),
            depth: Meters::new(0.2),
            width: Meters::new(0.35),
            crescents: true,
            unit_weight: PascalsPerMeter::new(15_000.0),
            cohesion: Pascals::new(5_000.0),
            friction: deg(30.0),
            tool_friction: deg(25.0),
            adhesion: Pascals::new(0.0),
            surcharge: Pascals::new(0.0),
            heaped: kn_units::Newtons::new(0.0),
            density: KilogramsPerCubicMeter::new(1500.0),
            speed: MetersPerSecond::new(speed),
        },
        turn: deg(40.0),
    }
}

/// By hand: a 0.35 m × 0.2 m slice at 2 m/s (ρ 1,500 kg/m³) is `ṁ = 210 kg/s`; turned through 40° with
/// `μ = tan 25°`, the lateral force is `ṁ v (sin ψ + μ (1 − cos ψ)) = 315.791 N` and the draft over the share's
/// `ṁ v ((1 − cos ψ) + μ sin ψ) + μ L = 371.406 N`. Standing still, the plough is its share.
#[test]
fn a_plough_adds_the_slices_turning_and_friction_to_its_share() {
    let still = body(0.0);
    let at_rest = plough(&still).unwrap();
    let share = cut(&still.share).unwrap();
    assert_eq!(at_rest.draft, share.draft);
    assert_eq!(at_rest.lateral.value(), 0.0);

    let moving = body(2.0);
    let force = plough(&moving).unwrap();
    let share = cut(&moving.share).unwrap();
    assert!((force.lateral.value() - 315.791).abs() < 1e-2, "{force:?}");
    assert!((force.draft.value() - share.draft.value() - 371.406).abs() < 1e-2, "{force:?}");
    assert_eq!(force.vertical, share.vertical);
}
