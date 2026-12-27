//! An arm of sprung joints that wedges on the ground it slides over (decisions §1597).

use kn_math::det::{atan2, cos, sin};
use kn_math::{DQuat, DVec3};
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms};

use crate::{
    BodyDesc, BodyId, ExternalKind, ExternalRowId, JointDesc, JointKind, MassProperties, Material, Pose, RowSide,
    Settings, Shape, World,
};

/// The arm's parts from the hand to a chest: each one's length, height and breadth, m, and mass, kg (a man's hand, forearm and
/// upper arm; Winter, *Biomechanics and Motor Control of Human Movement*, 4th ed., table 4.1), the chest with what hangs on it.
const PARTS: [([f64; 3], f64); 4] =
    [([0.10, 0.02, 0.08], 0.45), ([0.27, 0.06, 0.06], 1.2), ([0.30, 0.08, 0.08], 2.1), ([0.5, 0.25, 0.35], 45.0)];

/// An arm, its chest and its muscles, each with its stiffness and the most it turns with.
struct Arm {
    world: World,
    parts: Vec<BodyId>,
    muscles: Vec<(ExternalRowId, f64, f64)>,
}

impl Arm {
    /// A straight arm, `angle` off the ground from its palm up and back to a chest, the hand bent by `bend` at a wrist that turns with
    /// `wrist` N·m at the most, all sliding at `speed` the way the palm is ahead, over ground with a friction of 0.5. The wrist's muscles
    /// damp with `damping`, N·m·s, the elbow's and the shoulder's with three times that, and each is ten times as stiff, 1/s.
    fn sliding((angle, bend, speed): (f64, f64, f64), (wrist, damping): (f64, f64)) -> Self {
        let mut world = World::new(Settings::default());
        let skin = Material { friction: 0.5, ..Material::STEEL };
        let ground = Shape::cuboid(DVec3::new(40.0, 1.0, 40.0));
        world.add_body(&BodyDesc::fixed(ground, skin, Pose::at(DVec3::Y * -0.5))).unwrap();
        let up = DVec3::new(-cos(angle), sin(angle), 0.0);
        let turned = |d: DVec3| DQuat::from_rotation_z(atan2(d.y, d.x));
        let along = [DQuat::from_rotation_z(bend) * up, up, up, DVec3::NEG_X];
        let mut at = DVec3::Y * 0.03;
        let (mut parts, mut joints) = (Vec::new(), Vec::new());
        for ((size, m), d) in PARTS.into_iter().zip(along) {
            let [l, a, b] = size;
            let inertia =
                [a * a + b * b, l * l + b * b, l * l + a * a].map(|s| KilogramMetersSquared::new(m / 12.0 * s));
            let mass = MassProperties { mass: Kilograms::new(m), inertia, volume: CubicMeters::new(l * a * b) };
            let pose = Pose::new(at + d * (0.5 * l), turned(d));
            let part = BodyDesc::dynamic(Shape::cuboid(DVec3::new(l, a, b)), skin, pose).with_mass(mass);
            let part = world.add_body(&BodyDesc { velocity: DVec3::X * speed, ..part }).unwrap();
            world.set_group(part, 1);
            parts.push(part);
            at += d * l;
            joints.push(at);
        }
        let mut muscles = Vec::new();
        for ((pair, at), (most, damping)) in
            parts.windows(2).zip(joints).zip([(wrist, damping), (93.0, 3.0 * damping), (117.0, 3.0 * damping)])
        {
            let local = |b: BodyId| world.pose(b).unwrap().inverse().transform_point(at);
            let joint = JointDesc::new(JointKind::Ball, local(pair[1]), local(pair[0]), DVec3::X);
            let joint = world.add_joint(pair[1], pair[0], &joint).unwrap();
            let stiffness = 10.0 * damping;
            for j in [DVec3::X, DVec3::Y, DVec3::Z] {
                let muscle = ExternalKind::Compliant { stiffness, damping, position: 0.0, least: -most, most };
                let row = world.add_external_row(&[RowSide::Joint { joint, j }], muscle).unwrap();
                muscles.push((row, stiffness, most));
            }
        }
        Self { world, parts, muscles }
    }

    /// Its motion's energy, its height's and what its muscles could give back, J: a spring's up to where it holds its most, and
    /// that most over the rest of the way.
    fn energy(&self) -> f64 {
        let w = &self.world;
        let height = |(&b, (_, m)): (&BodyId, ([f64; 3], f64))| m * 9.81 * w.pose(b).unwrap().position.y;
        let stored = |&(row, k, most): &(ExternalRowId, f64, f64)| {
            let bent = w.external_row_position(row).unwrap().abs();
            if bent * k < most { 0.5 * k * bent * bent } else { most * (bent - 0.5 * most / k) }
        };
        w.kinetic_energy().value()
            + self.parts.iter().zip(PARTS).map(height).sum::<f64>()
            + self.muscles.iter().map(stored).sum::<f64>()
    }
}

/// A chest of 45 kg slides behind its own straight arm, whose palm the ground drags back under the shoulder: friction turns the arm into
/// the ground, the ground pushes harder for it, and no answer has the friction at half of that push (Painlevé's). No step of the
/// first quarter of a second gives the arm energy.
///
/// The muscles went in and out of their bounds six times, turn about with the ground's push, and were then cut to their bounds
/// with that push left standing: these made 35 J and up to 9.4 J in a step, and a person's hand once left the ground at 98 m/s.
#[test]
fn an_arm_that_wedges_on_the_ground_makes_no_energy() {
    for (angle, bend, muscles) in [(1.31, 1.0, (10.0, 150.0)), (1.15, -0.5, (21.5, 50.0))] {
        for speed in [3.5, 5.0, 6.5] {
            let mut arm = Arm::sliding((angle, bend, speed), muscles);
            let mut was = arm.energy();
            for step in 0..60 {
                arm.world.step();
                let now = arm.energy();
                assert!(now - was < 0.01, "{angle}, {speed} m/s: {} J in step {step}", now - was);
                was = now;
            }
        }
    }
}
