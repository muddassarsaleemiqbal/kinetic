//! The loads external rows put on a body, read with its joints' and contacts' ([`World::body_loads`]): what holds a
//! body still sums to its weight, whichever of them holds it (#107).

use kn_math::DVec3;
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms};

use crate::{
    BodyDesc, ExternalKind, JointDesc, JointKind, LoadCount, MassProperties, Material, Pose, RowSide, Settings, Shape,
    World,
};

/// A 100 kg block on a vertical slider below a post, standing on a spring row (a tyre's) 0.1 m beside its
/// centre, with a second row that carries a moment alone: at rest the slider's load, the two rows' and the block's
/// weight sum to nothing, forces and moments about its centre, to 0.2 % of the weight. The spring carries its
/// stiffness times how far the block sank; the index reads the same loads in the same order; and an idle row and a
/// removed one read none.
#[test]
fn the_loads_that_hold_a_body_on_its_rows_sum_to_its_weight() {
    let mut w = World::new(Settings::default());
    let shape = Shape::cuboid(DVec3::splat(0.2));
    let post = w.add_body(&BodyDesc::fixed(shape, Material::STEEL, Pose::at(DVec3::Y))).unwrap();
    let start = DVec3::Y * 0.5;
    let mass = MassProperties {
        mass: Kilograms::new(100.0),
        inertia: [KilogramMetersSquared::new(2.0); 3],
        volume: CubicMeters::new(shape.volume().value()),
    };
    let block = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(start)).with_mass(mass)).unwrap();
    w.set_group(post, 1);
    w.set_group(block, 1);
    let slider = JointDesc::new(JointKind::Slider { limits: None }, DVec3::Y * -0.5, DVec3::ZERO, DVec3::Y);
    w.add_joint(post, block, &slider).unwrap();
    let (k, twist) = (200e3, 30.0);
    let spring = |most: f64| ExternalKind::Compliant { stiffness: k, damping: 4e3, position: 0.0, least: 0.0, most };
    let side = RowSide::Body { body: block, force: DVec3::Y, point: start + DVec3::X * 0.1, moment: DVec3::ZERO };
    let stands = w.add_external_row(&[side], spring(f64::INFINITY)).unwrap();
    let turning = RowSide::Body { body: block, force: DVec3::ZERO, point: start, moment: DVec3::Z };
    let held = ExternalKind::Compliant { stiffness: 1.0, damping: 0.0, position: -twist, least: 0.0, most: 1e3 };
    let turns = w.add_external_row(&[turning], held).unwrap();
    let idle = w.add_external_row(&[side], spring(0.0)).unwrap();
    for _ in 0..960 {
        w.wake(block);
        w.step();
    }
    let weight = 100.0 * w.settings().gravity;
    let at = w.pose(block).unwrap().position;
    let (mut read, mut indexed) = (Vec::new(), Vec::new());
    let count = w.body_loads(block, &mut read);
    assert_eq!(
        count,
        LoadCount { joints: 1, contacts: 0, rows: 2 },
        "the slider and the two rows that carry: {read:?}"
    );
    let force: DVec3 = read.iter().map(|l| l.force).sum::<DVec3>() + weight;
    let moment: DVec3 = read.iter().map(|l| l.moment + (l.at - at).cross(l.force)).sum();
    let bound = 2e-3 * weight.length();
    assert!(force.length() < bound, "left over {force} of {weight}");
    assert!(moment.length() < 0.1 * bound, "left over {moment} N·m");
    let sank = start.y - at.y;
    assert!((read[1].force.y - k * sank).abs() < bound, "{} on {sank} m", read[1].force.y);
    assert!((read[2].moment.z - twist).abs() < 1e-3 * twist, "{}", read[2].moment);
    assert_eq!(w.indexed_loads(&w.load_index(), block, &mut indexed), count);
    assert_eq!(read, indexed);
    for row in [stands, turns, idle] {
        assert!(w.remove_external_row(row));
    }
    w.indexed_loads(&w.load_index(), block, &mut indexed);
    assert_eq!(indexed.len(), 1, "the slider alone: {indexed:?}");
}
