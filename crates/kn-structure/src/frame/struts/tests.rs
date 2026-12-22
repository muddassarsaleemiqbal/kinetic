//! STR-10's lattice jib.

use kn_body::Material;
use kn_math::DVec3;
use kn_units::{Meters, Newtons};

use crate::{Curve, Frame, JointLoad, Lattice, Scratch, Tube};

/// Bays.
const BAYS: usize = 12;

/// Twelve 1 m bays, 1 m square, of cold-formed S355 tube: chords 76.1 × 5, laces 33.7 × 3.2.
fn jib() -> Lattice {
    let tube = |diameter: f64, wall: f64| Tube { diameter: Meters::new(diameter), wall: Meters::new(wall) };
    Lattice {
        bays: BAYS,
        bay: Meters::new(1.0),
        width: Meters::new(1.0),
        chord: tube(0.0761, 0.005),
        lace: tube(0.0337, 0.0032),
        material: Material::STEEL,
        curve: Curve::C,
    }
}

/// The four chords' and four diagonals' loads across bay `i`: `(push, downward shear)` summed.
fn across(frame: &Frame, loads: &[JointLoad], i: usize) -> (f64, f64) {
    let (mut along, mut down) = (0.0, 0.0);
    for (b, l) in loads.iter().enumerate() {
        let beam = frame.beam(b).unwrap();
        let (a, e) = (frame.node_at(beam.a), frame.node_at(beam.b));
        let x = f64::from(u32::try_from(i).unwrap());
        if a.x < x + 0.5 && e.x > x + 0.5 {
            // The far half pushed by the near one, in the group's axes.
            let turn = kn_math::DMat3::from_quat(kn_math::DQuat::from_rotation_arc(DVec3::X, (e - a).normalize()));
            let force = turn * l.force;
            along += force.x;
            down += force.y;
        }
    }
    (along, down)
}

/// Raises the load on the jib a thousandth of `scale` at a time until it comes down, `pressed` giving `(press, side)` at
/// a load: the load the first strut buckled at (0 if it never stood with one buckled), the last it stood under, and the struts
/// buckled when it came down, in the order they went. At every load
/// every section carries the whole of it and no buckled strut more than its hinge can, and the first goes from a push
/// within 0.3 % of its resistance.
fn raise(scale: f64, at: impl Fn(f64) -> (f64, f64)) -> (f64, f64, Vec<usize>) {
    let jib = jib();
    let (frame, mut struts) = jib.build().unwrap();
    let mut scratch = Scratch::default();
    let (mut first, mut last, mut gone) = (0.0, 0.0, Vec::new());
    let mut before: Vec<JointLoad> = Vec::new();
    for k in 1..4_000 {
        let load = scale * f64::from(k) / 1_000.0;
        let (press, side) = at(load);
        let settled = struts.settle(&frame, &jib.pressed(Newtons::new(press), Newtons::new(side)), &mut scratch);
        gone = struts.bows().map(|(s, _)| s).collect();
        let Some(loads) = settled else { break };
        assert!(loads.iter().all(|l| l.force.is_finite() && l.moment.is_finite()));
        for i in 0..BAYS {
            let (along, down) = across(&frame, &loads, i);
            let (a, d) = (along - press, down.abs() - side);
            assert!(a.abs() + d.abs() < 1e-6 * (press + side), "bay {i}: {along}, {down}");
        }
        for (s, bow) in struts.bows() {
            let strut = struts.struts[s];
            let carried = strut.column.after_buckling(bow, strut.column.resistance(strut.curve)).value();
            let push = loads[strut.beam].force.x;
            assert!(push <= carried * (1.0 + 1e-6), "{push} over {carried}");
        }
        last = load;
        if first == 0.0 && !gone.is_empty() {
            first = load;
            let strut = struts.struts[gone[0]];
            let used = before[strut.beam].force.x / strut.column.resistance(strut.curve).value();
            assert!((0.997..=1.0).contains(&used), "buckled from {used} of its resistance");
        }
        before = loads;
    }
    (first, last, gone)
}

/// STR-10's lattice jib pulled across: by statics each side face's diagonal takes half the shear over the sine of its
/// 45°, so the first goes at `√2 N_b`, `N_b` its 1.414 m of 33.7 × 3.2 tube on curve c; welded joints bend a little of the
/// load round, 2 %. The frame passes its
/// shear on: the jib stands under a tenth more than broke the first, a dozen laces buckled, before it folds. Pressed
/// by 200 kN as well, its shortening chords load the laces too, and the first goes sooner.
#[test]
fn str_10_a_lattice_jib_sheds_its_laces_and_folds() {
    let by_hand = core::f64::consts::SQRT_2
        * jib().lace.column(Meters::new(core::f64::consts::SQRT_2), &Material::STEEL).resistance(Curve::C).value();
    let (first, last, gone) = raise(by_hand, |side| (0.0, side));
    assert!((first / by_hand - 1.0).abs() < 0.03, "first at {first} N against {by_hand}");
    assert!(last > 1.1 * first && gone.len() > 4, "stood to {last} N with {gone:?} buckled");
    let (sooner, last, _) = raise(by_hand, |side| (200e3, side));
    assert!(sooner < 0.99 * first && last > sooner, "{sooner} N, then {last}");
}

/// Pressed along alone, a quarter to each chord, the jib stands to the chords' own resistance on curve c, 1 m of 76.1 ×
/// 5 tube each, within 1 %; the first chord to go takes it down, nothing beside it having the push to spare.
#[test]
fn str_10_a_pressed_jib_goes_with_its_first_chord() {
    let by_hand = 4.0 * jib().chord.column(Meters::new(1.0), &Material::STEEL).resistance(Curve::C).value();
    let (first, last, gone) = raise(by_hand, |press| (press, 0.0));
    assert!(first == 0.0 && (last / by_hand - 1.0).abs() < 0.01, "stood to {last} N against {by_hand}");
    let (_, struts) = jib().build().unwrap();
    let short = struts.struts[gone[0]].column.length.value();
    assert!((short - 1.0).abs() < 1e-9 && gone[0] % 3 == 1, "strut {} went first", gone[0]);
}
