//! Bench 4's windlass on her foredeck, drawn some three times as large as it is: its motor, the worm it turns, the wheel on that, and the gypsy that the chain goes round.

use core::f64::consts::FRAC_PI_2;

use kn_math::{DQuat, DVec3};
use kn_physics::Pose;
use kn_shell::works::{Bit, IRON, STEEL, Spin, Works};
use kn_shell::{Paint, Placed};
use kn_stress::air_water::Heaving;

/// Where it stands, from her middle, m, and where her chain leaves her.
const DECK: DVec3 = DVec3::new(4.3, 1.55, 0.0);
const ROLLER: DVec3 = DVec3::new(5.6, 0.95, 0.0);
/// The worm wheel's radius and the gypsy's, m, and how far to her side that is.
const WHEEL: f64 = 0.34;
const GYPSY: (f64, f64) = (0.2, 0.3);
const BRONZE: Paint = Paint { rgb: [186, 132, 62], metal: true };

/// Its pieces, the lab's clock at `speed` of real time.
pub(crate) fn pieces(rig: &Heaving, speed: f64) -> Vec<Bit> {
    let mut works = Works::new(speed);
    let Some(pose) = rig.pose() else { return Vec::new() };
    let (motor, ratio) = (rig.reading().windlass.motor.value(), rig.windlass().spec.worm.ratio);
    let spin = Spin { angle: rig.windlass().turned().value(), rate: motor };
    let slow = spin.geared(1.0 / ratio);
    let at =
        |x: f64, y: f64, z: f64, turn: DQuat| Placed::of(&pose.compose(&Pose::new(DECK + DVec3::new(x, y, z), turn)));
    let (aft, abeam) = (DQuat::from_rotation_y(core::f64::consts::PI), DQuat::from_rotation_y(-FRAC_PI_2));
    works.electric(&at(-0.75, -WHEEL - 0.06, 0.0, aft), 0.6, spin);
    works.shaft((0.7, 0.07), STEEL, &at(0.0, -WHEEL - 0.06, 0.0, DQuat::IDENTITY), spin);
    works.shaft((0.12, WHEEL), BRONZE, &at(0.0, 0.0, 0.0, abeam), slow);
    works.shaft((0.7, 0.05), STEEL, &at(0.0, 0.0, 0.2, abeam), slow);
    works.shaft((0.16, GYPSY.0), IRON, &at(0.0, 0.0, GYPSY.1, abeam), slow);
    // Its chain, from the roller over the gypsy and down into her locker.
    let from = |p: DVec3| pose.transform_point(p);
    let over = DECK + DVec3::new(0.0, GYPSY.0, GYPSY.1);
    let down = DECK + DVec3::new(-GYPSY.0, -0.6, GYPSY.1);
    works.rope(&[from(ROLLER), from(over), from(DECK + DVec3::new(-GYPSY.0, 0.0, GYPSY.1)), from(down)], 0.06);
    works.bits
}

#[cfg(test)]
mod tests {
    use kn_stress::air_water::{Against, Heaving};

    use super::pieces;

    /// What turns in the windlass is seen to turn (`PLAN.md` §14.2): heaving her anchor in, its motor, its worm,
    /// its wheel and its gypsy all move between two frames, and they are the same pieces throughout.
    #[test]
    fn what_turns_in_the_windlass_is_seen_to_turn() {
        let mut rig = Heaving::new(Against::Breeze);
        for _ in 0..30 {
            rig.frame();
        }
        let before = pieces(&rig, 1.0);
        assert!(!before.is_empty(), "nothing of the windlass is drawn");
        rig.frame();
        let after = pieces(&rig, 1.0);
        assert!(before.len() == after.len(), "its pieces come and go: {} then {}", before.len(), after.len());
        let same = before.iter().zip(&after).all(|(a, b)| a.shape == b.shape && a.paint == b.paint);
        assert!(same, "a piece of it changed its shape or its paint");
        let moved = before.iter().zip(&after).filter(|(a, b)| a.at != b.at).count();
        assert!(moved > 0, "none of its {} pieces moved while she heaved", before.len());
    }
}
