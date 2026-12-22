//! Two trailers' drawbars on tow balls, let go level and swinging sideways: one on a coupling head, which turns 90° to
//! each side, 20° up and down and no farther (the least a class B coupling must give: UN Regulation 55, Annex 5, 2.4),
//! and one on a ball with no head, which drops right down its post. The head's drawbar droops to its stop and swings to
//! and fro between the ends of its turn.

use kn_math::DVec3;
use kn_physics::{BallLimits, BodyDesc, JointDesc, JointId, JointKind, Material, Pose, Shape};
use kn_units::Radians;

use crate::look::Look;
use crate::sim::Lab;

/// The post and the drawbar, m.
const POST: DVec3 = DVec3::new(0.12, 1.6, 0.12);
const BAR: DVec3 = DVec3::new(1.4, 0.08, 0.08);
/// How far the bar's middle is from the ball, m: clear of the post when it hangs.
const OUT: f64 = 0.85;
/// The ball's height over the post's top, m.
const NECK: f64 = 0.1;
/// How fast the bar swings round as it is let go, rad/s.
const ROUND: f64 = 1.5;

/// A coupling head's turn about a vertical ball: 20° up and down, 90° round each way.
const HEAD: BallLimits = BallLimits {
    swing: Radians::new(core::f64::consts::PI / 9.0),
    twist: [Radians::new(-core::f64::consts::FRAC_PI_2), Radians::new(core::f64::consts::FRAC_PI_2)],
};

/// Builds both at `at`; the joints, the one with a head first.
pub(super) fn hitches(lab: &mut Lab, at: DVec3) -> Vec<JointId> {
    let mut joints = Vec::new();
    for (z, limits) in [(-1.5, Some(HEAD)), (1.5, None)] {
        let foot = at + DVec3::new(0.0, POST.y / 2.0, z);
        let post = BodyDesc::fixed(Shape::cuboid(POST), Material::STEEL, Pose::at(foot));
        let Some(post) = lab.add(post, Look::Plain) else { continue };
        let up = DVec3::Y * (POST.y / 2.0 + NECK);
        let bar = BodyDesc {
            velocity: DVec3::NEG_Z * (ROUND * OUT),
            angular_velocity: DVec3::Y * ROUND,
            ..BodyDesc::dynamic(Shape::cuboid(BAR), Material::STEEL, Pose::at(foot + up + DVec3::X * OUT))
        };
        let Some(bar) = lab.add(bar, Look::Plain) else { continue };
        let ball = JointDesc::new(JointKind::Ball, up, DVec3::NEG_X * OUT, DVec3::Y);
        let Ok(joint) = lab.world.add_joint(post, bar, &ball) else { continue };
        if limits.is_some() {
            lab.world.set_ball_limits(joint, limits);
        }
        joints.push(joint);
    }
    joints
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The head's bar stops at 20° down and 90° round; the other falls on down.
    #[test]
    fn a_coupling_head_holds_its_drawbar_up() {
        let mut lab = Lab::new();
        let joints = hitches(&mut lab, DVec3::ZERO);
        let (mut lowest, mut most): (f64, f64) = (0.0, 0.0);
        for step in 0..960 {
            lab.world.step();
            let [free, _] = lab.world.ball_turn(joints[1]).unwrap().map(Radians::value);
            lowest = lowest.max(free);
            if step > 240 {
                let [drop, round] = lab.world.ball_turn(joints[0]).unwrap().map(|a| a.value().to_degrees());
                assert!((drop - 20.0).abs() < 0.2 && round.abs() < 90.2, "{drop} down, {round} round");
                most = most.max(round);
            }
        }
        assert!(most > 89.9 && lowest > 1.4, "{most} round, {lowest} down");
    }
}
