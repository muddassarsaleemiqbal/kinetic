//! A welded group breaking (`damage-wear-structure.md` §8.1): STR-09, a split keeps the group's mass, momentum and
//! energy; STR-14, a weld spiked far past its ultimate breaks alone, event to event.

use kn_math::{DMat3, DVec3};
use kn_units::Meters;

use crate::{BodyDesc, BodyId, JointDesc, JointId, JointKind, Material, Member, Pose, Section, Settings, Shape, World};

/// A steel bar's size, m: 0.2 long, 50 mm square.
const BAR: DVec3 = DVec3::new(0.2, 0.05, 0.05);

/// A bar's mass and principal moments.
fn bar_mass() -> (f64, DVec3) {
    let m = Material::STEEL.density.value() * BAR.x * BAR.y * BAR.z;
    let i = |a: f64, b: f64| m * (a * a + b * b) / 12.0;
    (m, DVec3::new(i(BAR.y, BAR.z), i(BAR.x, BAR.z), i(BAR.x, BAR.y)))
}

/// A square weld of side `side`, m.
fn weld(side: f64) -> Member {
    Member { section: Section::Rectangle { y: Meters::new(side), z: Meters::new(side) }, material: Material::STEEL }
}

/// `n` bars end to end along x from `start` (their first's left end), each moving with the rigid motion of
/// `(v, spin)` about the origin, welded by `welds(k)` between bar k and k + 1. In no gravity.
fn chain(
    w: &mut World,
    n: u32,
    start: DVec3,
    (v, spin): (DVec3, DVec3),
    welds: &dyn Fn(u32) -> Member,
) -> (Vec<BodyId>, Vec<JointId>) {
    let mut bars = Vec::new();
    let mut joints = Vec::new();
    for k in 0..n {
        let centre = start + DVec3::X * (BAR.x * (f64::from(k) + 0.5));
        let mut d = BodyDesc::dynamic(Shape::cuboid(BAR), Material::STEEL, Pose::at(centre));
        d.velocity = v + spin.cross(centre);
        d.angular_velocity = spin;
        let bar = w.add_body(&d).unwrap();
        if let Some(&prev) = bars.last() {
            let half = DVec3::X * (BAR.x / 2.0);
            let desc = JointDesc::new(JointKind::Fixed, half, -half, DVec3::X).with_member(welds(k - 1));
            joints.push(w.add_joint(prev, bar, &desc).unwrap());
        }
        bars.push(bar);
    }
    (bars, joints)
}

/// The bars' total linear momentum, angular momentum about the origin and kinetic energy.
fn motion(w: &World, bars: &[BodyId]) -> (DVec3, DVec3, f64) {
    let (m, moments) = bar_mass();
    let (mut p, mut l, mut e) = (DVec3::ZERO, DVec3::ZERO, 0.0);
    for &b in bars {
        let (pose, (v, spin)) = (w.pose(b).unwrap(), w.velocity(b).unwrap());
        let r = DMat3::from_quat(pose.rotation);
        let inertia = r * DMat3::from_diagonal(moments) * r.transpose();
        let own = inertia * spin;
        p += v * m;
        l += pose.position.cross(v * m) + own;
        e += 0.5 * m * v.length_squared() + 0.5 * spin.dot(own);
    }
    (p, l, e)
}

/// STR-09: ten bars welded in a line, flying at 10 m/s across it and spinning at 5 rad/s about their long axis's
/// normal through their middle, the middle weld far weaker than the rest (0.5 mm square: the spin's pull, about 250 N,
/// is twice its strength). It breaks on the first step, alone, and the two halves fly on with the group's mass (the
/// same bars), linear and angular momentum and kinetic energy, to 1e-12 of each.
#[test]
fn str_09_a_spinning_group_split_in_flight_keeps_its_momentum_and_energy() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let middle = 4;
    let strong = |k: u32| if k == middle { weld(0.000_5) } else { weld(0.03) };
    let motion0 = (DVec3::Z * 10.0, DVec3::Y * 5.0);
    let (bars, joints) = chain(&mut w, 10, DVec3::X * -1.0, motion0, &strong);
    let (p0, l0, e0) = motion(&w, &bars);
    w.step();
    let broken: Vec<usize> = (0..joints.len()).filter(|&k| w.is_broken(joints[k])).collect();
    assert_eq!(broken, vec![4], "broken welds");
    let (p1, l1, e1) = motion(&w, &bars);
    assert!((p1 - p0).length() <= 1e-12 * p0.length(), "momentum {p0} then {p1}");
    assert!((l1 - l0).length() <= 1e-12 * l0.length(), "angular momentum {l0} then {l1}");
    assert!((e1 / e0 - 1.0).abs() <= 1e-12, "energy {e0} then {e1}");
}

/// STR-14: ten bars welded from a wall (each weld 30 mm square, S355: ultimate moment 2,115 N·m), their tip struck
/// sideways for one step at 3 times the root's ultimate (3,172 N at 2 m). Exactly one weld breaks, the root's, and
/// none after it.
#[test]
fn str_14_a_chain_spiked_to_three_times_ultimate_loses_one_weld() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let wall = Shape::cuboid(DVec3::splat(0.4));
    let wall = w.add_body(&BodyDesc::fixed(wall, Material::CONCRETE, Pose::at(DVec3::new(-0.2, 2.0, 0.0)))).unwrap();
    let (bars, mut joints) = chain(&mut w, 10, DVec3::Y * 2.0, (DVec3::ZERO, DVec3::ZERO), &|_| weld(0.03));
    let half = DVec3::X * (BAR.x / 2.0);
    let root = JointDesc::new(JointKind::Fixed, DVec3::new(0.2, 0.0, 0.0), -half, DVec3::X).with_member(weld(0.03));
    joints.insert(0, w.add_joint(wall, bars[0], &root).unwrap());
    let ultimate = Material::STEEL.ultimate_strength.value() * 0.03 * 0.03 * 0.03 / 6.0;
    let tip = *bars.last().unwrap();
    let at = w.pose(tip).unwrap().position + half;
    w.apply_force(tip, DVec3::Y * (3.0 * ultimate / 2.0), at);
    w.step();
    let first = joints.iter().filter(|&&j| w.is_broken(j)).count();
    for _ in 0..60 {
        w.step();
    }
    let all: Vec<usize> = (0..joints.len()).filter(|&k| w.is_broken(joints[k])).collect();
    assert_eq!((first, all), (1, vec![0]), "breaks at the spike, then in all");
}

/// A weld given a weaker member while it carries its load (steel softened in a fire): two bars spinning at 5 rad/s
/// hold on a 30 mm weld (their pull is about 10 N); given a 0.1 mm weld (about 5 N at 470 MPa) it breaks on the next
/// step; a member of no strength, or a broken joint, is refused and counted.
#[test]
fn a_weld_softened_under_load_breaks_on_the_next_step() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let (_, joints) = chain(&mut w, 2, DVec3::X * -0.2, (DVec3::ZERO, DVec3::Y * 5.0), &|_| weld(0.03));
    let joint = joints[0];
    w.step();
    assert!(!w.is_broken(joint));
    let mut limp = weld(0.03);
    limp.material.ultimate_strength = kn_units::Pascals::new(0.0);
    let refused = w.refused();
    assert!(!w.set_joint_member(joint, limp));
    assert_eq!(w.refused(), refused + 1);
    assert!(w.set_joint_member(joint, weld(0.000_1)));
    w.step();
    assert!(w.is_broken(joint));
    assert!(!w.set_joint_member(joint, weld(0.03)));
}

/// A weld that closes a loop broken by hand: a bar welded to two walls hangs from both; broken at one wall it hangs
/// from the other, broken there too it falls free; a second break of the same weld is refused.
#[test]
fn a_loop_weld_broken_by_hand_lets_its_body_go() {
    let mut w = World::new(Settings::default());
    let wall = |x: f64, w: &mut World| {
        let d = BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(DVec3::new(x, 1.0, 0.0)));
        w.add_body(&d).unwrap()
    };
    let (left, right) = (wall(-0.15, &mut w), wall(0.15, &mut w));
    let bar = w.add_body(&BodyDesc::dynamic(Shape::cuboid(BAR), Material::STEEL, Pose::at(DVec3::Y))).unwrap();
    let half = DVec3::X * (BAR.x / 2.0);
    let at = DVec3::X * 0.05;
    let a =
        w.add_joint(left, bar, &JointDesc::new(JointKind::Fixed, at, -half, DVec3::X).with_member(weld(0.03))).unwrap();
    let b = w
        .add_joint(right, bar, &JointDesc::new(JointKind::Fixed, -at, half, DVec3::X).with_member(weld(0.03)))
        .unwrap();
    for _ in 0..60 {
        w.step();
    }
    assert!(w.pose(bar).unwrap().position.y > 0.999);
    assert!(w.break_joint_now(b) && w.is_broken(b));
    assert!(!w.break_joint_now(b));
    for _ in 0..60 {
        w.step();
    }
    assert!(w.pose(bar).unwrap().position.y > 0.99, "fell with one weld left");
    assert!(w.break_joint_now(a));
    for _ in 0..60 {
        w.step();
    }
    // A quarter of a second of free fall: ½ g t² = 0.31 m.
    let y = w.pose(bar).unwrap().position.y;
    assert!((1.0 - y - 0.5 * 9.80665 * 0.0625).abs() < 0.02, "fell to {y}");
}
