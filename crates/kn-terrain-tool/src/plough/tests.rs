use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Pascals, PascalsPerMeter, Radians};

use super::body::{PloughBody, face, plough};
use crate::cutting::{Tool, cut};

fn deg(d: f64) -> Radians {
    Radians::new(d.to_radians())
}

fn body(speed: f64) -> PloughBody {
    PloughBody {
        share: Tool {
            rake: deg(25.0),
            depth: Meters::new(0.2),
            slope: Radians::new(0.0),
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
        board: Meters::new(0.0),
        rust: 0.0,
        clogged: 0.0,
    }
}

/// By hand: a 0.35 m × 0.2 m slice at 2 m/s (ρ 1,500 kg/m³) is `ṁ = 210 kg/s`; turned through 40° with
/// `μ = tan 25°`, the lateral force is `ṁ v (sin ψ + μ (1 − cos ψ)) = 315.791 N` and the draft over the share's
/// `ṁ v ((1 − cos ψ) + μ sin ψ) + μ L = 371.406 N`. Lifted over its corner, `15 · 0.07 (0.403113 − 0.2) / 2` kN more, 106.634 N: all that a plough standing still adds to its share.
#[test]
fn a_plough_adds_the_slices_turning_and_friction_to_its_share() {
    let still = body(0.0);
    let at_rest = plough(&still).unwrap();
    let share = cut(&face(&still.share)).unwrap();
    assert!((at_rest.draft.value() - share.draft.value() - 106.634).abs() < 1e-2, "{at_rest:?}");
    assert_eq!(at_rest.lateral.value(), 0.0);

    let moving = body(2.0);
    let force = plough(&moving).unwrap();
    let share = cut(&face(&moving.share)).unwrap();
    assert!((force.lateral.value() - 315.791).abs() < 1e-2, "{force:?}");
    assert!((force.draft.value() - share.draft.value() - 371.406 - 106.634).abs() < 1e-2, "{force:?}");
    assert_eq!(force.vertical, share.vertical);
}

/// By hand, the same slice over a board 0.7 m long, wholly clogged: nothing is turned, the slice shears over soil at
/// `tan 30° ṁ v + c w ℓ / ψ` = 242.487 + 1,754.683 N, and is pushed at `ṁ v` = 420 N. Lateral `F (1 − cos ψ)` = 467.249 N; draft over
/// the share's `420 + F sin ψ + μ L` = 1,921.638 N. Half as much rust, still scouring, only roughens half the board.
#[test]
fn a_clogged_board_pushes_its_slice_and_shears_soil_on_soil() {
    let clean = PloughBody { board: Meters::new(0.7), ..body(2.0) };
    let share = cut(&face(&clean.share)).unwrap().draft.value();
    let clogged = plough(&PloughBody { clogged: 1.0, ..clean }).unwrap();
    assert!((clogged.lateral.value() - 467.249).abs() < 1e-2, "{clogged:?}");
    assert!((clogged.draft.value() - share - 1_921.638).abs() < 1e-2, "{clogged:?} over {share}");
    let rough = 0.5 * (libm::tan(30_f64.to_radians()) + libm::tan(25_f64.to_radians())) * 420.0 + 0.5 * 1_754.683;
    let rusty = plough(&PloughBody { rust: 0.5, ..clean }).unwrap();
    let hand = 420.0 * libm::sin(40_f64.to_radians()) + rough * (1.0 - libm::cos(40_f64.to_radians()));
    assert!((rusty.lateral.value() - hand).abs() < 1e-2, "{rusty:?} against {hand}");
}

/// By hand: from 25° at its edge a 0.35 m high face of radius 0.35 / cos 25° = 0.38618 m comes to 67.14° at 0.2 m, 0.19265 m behind the edge: a
/// chord of 46.07°. In fine sandy loam the pull down on a bottom is measured at 0.35 to 0.45 of its draft, and more in sand (H. Raheman, *Design of
/// Farm Machinery*, NPTEL, lecture 3).
#[test]
fn a_slice_bears_on_a_face_that_curves_up() {
    let still = body(0.0);
    assert!((face(&still.share).rake.value() - deg(46.07).value()).abs() < 1e-4);
    let loam = PloughBody { board: Meters::new(0.7), ..body(1.5) };
    let share = Tool { tool_friction: deg(20.0), adhesion: Pascals::new(1_000.0), ..loam.share };
    let force = plough(&PloughBody { share, ..loam }).unwrap();
    let down = force.vertical.value() / force.draft.value();
    println!("{force:?}, {down}");
    assert!((0.25..0.45).contains(&down), "{down}");
}

/// By hand: the same slice standing still on a board 0.7 m long weighs 735 N on it. It is tipped to its balance at `atan(0.35 / 0.2)` = 1.05165 rad, over which the board carries
/// 0.55182 of it on the mean, and rubs with `tan 25°` of that, 189.129 N, on top of the lift's 106.634. Half of the weight, 367.5 N, bears the plough down. A clogged board
/// tips nothing.
#[test]
fn a_slice_lies_on_the_board_that_tips_it_over() {
    let still = PloughBody { board: Meters::new(0.7), ..body(0.0) };
    let share = cut(&face(&still.share)).unwrap();
    let force = plough(&still).unwrap();
    assert!((force.draft.value() - share.draft.value() - 295.763).abs() < 1e-2, "{force:?}");
    assert!((force.vertical.value() - share.vertical.value() - 367.5).abs() < 1e-9, "{force:?}");
    let clogged = plough(&PloughBody { clogged: 1.0, ..still }).unwrap();
    assert_eq!(clogged.vertical, share.vertical);
}
