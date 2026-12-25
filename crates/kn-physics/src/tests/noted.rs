//! Many craft's loads noted side by side and put on the world together (`world/notes/together.rs`): the world is then as if each had
//! put its own on it in turn.

use kn_math::DVec3;
use kn_units::{NewtonMeterSecondsPerRadian, NewtonMeters, Newtons};

use crate::{
    BodyDesc, BodyId, Burden, Drive, Effort, ExternalKind, ExternalRowId, JointId, JointKind, Material, Notebook, Pose,
    RowSide, Settings, Shape, World,
};

/// Craft enough that their notes go on several threads.
const CRAFT: usize = 400;

/// Three shafts on one post, a clutch and a spring between two of them, and a brake shoe on the first: a stop that presses it and
/// the friction under that.
struct Craft {
    number: usize,
    shafts: [(BodyId, JointId); 3],
    clutch: ExternalRowId,
    spring: ExternalRowId,
    shoe: [ExternalRowId; 2],
}

/// How the shoe's friction acts on its shaft's rim.
fn rim(w: &World, body: BodyId, along: DVec3) -> [RowSide; 1] {
    let point = w.pose(body).unwrap().position + DVec3::Y * 0.1;
    [RowSide::Body { body, force: along, point, moment: DVec3::ZERO }]
}

const fn bounded(cap: f64, rate: f64) -> ExternalKind {
    ExternalKind::Bounded { cap, slope: 0.0, rate }
}

fn spring(position: f64) -> ExternalKind {
    let (least, most) = (f64::NEG_INFINITY, f64::INFINITY);
    ExternalKind::Compliant { stiffness: 300.0, damping: 2.0, position, least, most }
}

impl Craft {
    fn new(w: &mut World, number: usize) -> Self {
        let at = DVec3::new(0.0, 2.0, f64::from(u32::try_from(number).unwrap()));
        let shape = Shape::cuboid(DVec3::splat(0.2));
        let post = BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(at));
        let post = w.add_body(&post).unwrap();
        let shafts = [-0.4, 0.4, 0.8].map(|x| {
            let at = at + DVec3::X * x;
            let body = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(at))).unwrap();
            let hinge = super::joint_here(w, JointKind::Hinge { limits: None }, post, body, at, DVec3::X);
            (body, w.add_joint(post, body, &hinge).unwrap())
        });
        let across = [(0, DVec3::X), (1, -DVec3::X)].map(|(k, j)| RowSide::Joint { joint: shafts[k].1, j });
        let clutch = w.add_external_row(&across, bounded(5.0, 0.0)).unwrap();
        let spring = w.add_external_row(&across, spring(0.0)).unwrap();
        let shoe = [ExternalKind::Unilateral { gap: 0.0 }, bounded(1.0, 0.0)];
        let shoe = [0, 1].map(|k| {
            let sides = rim(w, shafts[0].0, [DVec3::Y, DVec3::Z][k]);
            w.add_external_row(&sides, shoe[k]).unwrap()
        });
        Self { number, shafts, clutch, spring, shoe }
    }

    /// Its loads for step `step`: some of them no change, some of another sort than before, and some refused.
    fn load(&self, w: &mut impl Burden, step: usize) {
        let turn = f64::from(u32::try_from((self.number + step) % 7).unwrap());
        for (k, (_, joint)) in self.shafts.iter().enumerate() {
            let torque = NewtonMeters::new(if k == 0 { 4.0 * turn - 6.0 } else { 3.0 });
            w.set_joint_drive(*joint, Drive::Torque { torque, damping: NewtonMeterSecondsPerRadian::new(0.5 * turn) });
        }
        let clutch = if self.number == 11 { f64::NAN } else { 5.0 + turn };
        w.set_external_row(self.clutch, bounded(clutch, if turn > 4.0 { 1.0 } else { 0.0 }));
        w.set_external_row(self.spring, spring(0.01 * turn));
        let sides = rim(w.world(), self.shafts[0].0, DVec3::new(0.0, 0.1 * turn, 1.0));
        w.set_external_row_sides(self.shoe[1], &sides);
        w.tie_friction(self.shoe[1], self.shoe[0], 0.1 * turn, Newtons::new(1.0));
        if self.number.is_multiple_of(5) {
            w.apply_force(self.shafts[1].0, DVec3::Z * turn, DVec3::new(0.0, 2.1, 0.0));
        }
    }
}

/// Four hundred craft step alike whether their loads are put on one by one or together, noted in the order they were made in, where
/// each one's rows and joints come after the last one's, or backwards, where they do not.
#[test]
fn many_craft_put_on_together_as_in_turn() {
    let stand = || {
        let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
        let craft: Vec<Craft> = (0..CRAFT).map(|n| Craft::new(&mut w, n)).collect();
        // One row is there no more and one shaft is locked.
        w.remove_external_row(craft[7].spring);
        w.lock_joint(craft[9].shafts[2].1, Effort::Torque(NewtonMeters::new(50.0))).unwrap();
        (w, craft)
    };
    for backwards in [false, true] {
        let ((mut one, mut craft), (mut all, _)) = (stand(), stand());
        if backwards {
            craft.reverse();
        }
        for step in 0..12 {
            craft.iter().for_each(|c| c.load(&mut one, step));
            let noted = craft.iter().map(|c| {
                let mut notes = Notebook::new(&all);
                c.load(&mut notes, step);
                notes.close()
            });
            let noted = noted.collect();
            all.take_all(noted);
            assert_eq!(one.refused(), all.refused(), "step {step}");
            assert!(one.save().unwrap() == all.save().unwrap(), "step {step}, backwards {backwards}: put on otherwise");
            one.step();
            all.step();
        }
        assert!(one.save().unwrap() == all.save().unwrap(), "backwards {backwards}: stepped otherwise");
        assert!(one.refused() >= 24, "the clutch that is none and the spring that is gone are refused");
    }
}
