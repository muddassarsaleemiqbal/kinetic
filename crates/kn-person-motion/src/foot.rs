//! The feet on uneven ground (`person-motion-interaction.md` §2.1, steps 3 and 4).
//!
//! - **The sole on the ground.** A planted boot's sole is turned to lie on the ground's normal, the turn split into
//!   pitch about the foot's lateral axis and roll about its long axis and clamped to the ankle's range: 45° of
//!   plantar flexion to 25° of dorsiflexion and 22° of roll either way (`kn-person-body`'s ranges, §1.4).
//! - **The pelvis lowered.** When the lower foot would need the leg stretched past 96 % of its length to reach its
//!   ground, the pelvis comes down by the shortfall, so both feet keep their contact on a slope or a stair.

use kn_math::{DQuat, DVec3, det};
use kn_person_body::Joint;
use kn_person_body::limits::range;
use kn_units::{Meters, Radians};

/// The share of the leg's length past which the pelvis comes down (§2.1's 96 %).
pub const STRETCH: f64 = 0.96;

/// A sole's turn to lie on the ground.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SoleTurn {
    /// Toes up positive (dorsiflexion), after the ankle's range.
    pub pitch: Radians,
    /// Toward the foot's outside positive, after the ankle's range.
    pub roll: Radians,
    /// The boot's world rotation: facing `heading` on the clamped plane.
    pub rotation: DQuat,
    /// Whether the range clamped it, so the sole only partly lies on the ground.
    pub clamped: bool,
}

/// The turn that lays a sole facing `heading` (horizontal unit vector) on ground of normal `normal` (world), on the
/// side `outward` (the foot's outside, a horizontal unit vector across the heading).
#[must_use]
pub fn sole_on(normal: DVec3, heading: DVec3, outward: DVec3) -> SoleTurn {
    let n = normal.normalize_or(DVec3::Y);
    let r = range(Joint::AnkleRight);
    // The slope along the foot raises the toes; across it, rolls the foot.
    // The roll is taken in the pitched foot, about its own long axis: the two together turn the sole's normal onto `n`.
    let roll_raw = det::atan2(-n.dot(outward), n.y);
    let pitch_raw = det::atan2(-n.dot(heading), det::hypot(n.y, n.dot(outward)));
    let pitch = det::clamp(pitch_raw, r.flexion[0].value(), r.flexion[1].value());
    let roll = det::clamp(roll_raw, r.abduction[0].value(), r.abduction[1].value());
    let clamped = (pitch - pitch_raw).abs() > 1e-12 || (roll - roll_raw).abs() > 1e-12;
    let across = heading.cross(DVec3::Y).normalize_or(DVec3::Z);
    let face = DQuat::from_rotation_arc(DVec3::X, heading.normalize_or(DVec3::X));
    let sign = if outward.dot(across) >= 0.0 { 1.0 } else { -1.0 };
    let rotation = DQuat::from_axis_angle(heading, -sign * roll) * DQuat::from_axis_angle(across, pitch) * face;
    SoleTurn { pitch: Radians::new(pitch), roll: Radians::new(roll), rotation, clamped }
}

/// How far the pelvis comes down so neither leg stretches past [`STRETCH`] of its length `leg` (hip to ankle) to
/// reach its ankle target: hips `hips`, ankle targets `ankles`, world.
#[must_use]
pub fn pelvis_drop(hips: [DVec3; 2], ankles: [DVec3; 2], leg: Meters) -> Meters {
    let most = STRETCH * leg.value();
    let mut drop = 0.0_f64;
    for (h, a) in hips.iter().zip(ankles.iter()) {
        let d = *a - *h;
        let across = det::hypot(d.x, d.z);
        if across >= most {
            continue;
        }
        let below = -d.y;
        let reach = det::sqrt(most * most - across * across);
        drop = det::max(drop, below - reach);
    }
    Meters::new(det::max(drop, 0.0))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// On a 20° slope rising ahead, the sole pitches toes up 20°; across a 30° slope it rolls only to the ankle's
    /// 22°, and says so.
    #[test]
    fn sole_lies_on_slopes_within_range() {
        let a = 20_f64.to_radians();
        let up_ahead = DVec3::new(-kn_math::det::sin(a), kn_math::det::cos(a), 0.0);
        let t = sole_on(up_ahead, DVec3::X, DVec3::Z);
        assert!((t.pitch.value() - a).abs() < 1e-12 && !t.clamped);
        // The sole's normal is the ground's.
        assert!((t.rotation * DVec3::Y - up_ahead).length() < 1e-12);
        let b = 30_f64.to_radians();
        let across = DVec3::new(0.0, kn_math::det::cos(b), kn_math::det::sin(b));
        let t = sole_on(across, DVec3::X, DVec3::Z);
        assert!(t.clamped);
        assert!((t.roll.value().abs() - 22_f64.to_radians()).abs() < 1e-12, "{}", t.roll.value());
    }

    /// On ground that rises ahead and to the side at once, 20° and 15°, the sole still lies on it: pitched and rolled, its normal
    /// is the ground's.
    #[test]
    fn sole_lies_on_a_slope_across_its_way() {
        let (a, b) = (20_f64.to_radians(), 15_f64.to_radians());
        let n = DVec3::new(-kn_math::det::tan(a), 1.0, kn_math::det::tan(b)).normalize();
        for outward in [DVec3::Z, DVec3::NEG_Z] {
            let t = sole_on(n, DVec3::X, outward);
            assert!(!t.clamped && (t.rotation * DVec3::Y - n).length() < 1e-12, "{}", t.rotation * DVec3::Y);
        }
    }

    /// Standing with one foot on a 180 mm stair, the pelvis drops just enough for the lower foot.
    #[test]
    fn pelvis_drops_for_the_lower_foot() {
        let leg = Meters::new(0.85);
        let hips = [DVec3::new(0.0, 0.92, -0.09), DVec3::new(0.0, 0.92, 0.09)];
        let ankles = [DVec3::new(0.0, 0.07, -0.09), DVec3::new(0.15, 0.25, 0.09)];
        let drop = pelvis_drop(hips, ankles, leg).value();
        assert!((drop - (0.85 - 0.96 * 0.85)).abs() < 1e-12, "{drop}");
        let lower = [hips[0] - DVec3::Y * drop, hips[1] - DVec3::Y * drop];
        assert!((lower[0] - ankles[0]).length() <= 0.96 * 0.85 + 1e-12);
    }
}
