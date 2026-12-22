//! The inverse and forward kinematics.

use kn_math::{DMat3, DQuat, DVec3, det};
use kn_person_body::skeleton::Side;
use kn_units::{Meters, Radians};

use super::{Angles, Limb};

/// Where the limb's tip must be and how its end segment must be turned from its rest, in the limb's frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Target {
    /// The tip (the palm's grip point, or the ankle).
    pub tip: DVec3,
    /// The end segment's rotation from hanging at rest.
    pub rotation: DQuat,
}

/// Why a target cannot be reached.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Refusal {
    /// The end joint would stand farther from the root than the limb reaches.
    OutOfReach {
        /// How far it would stand.
        distance: Meters,
        /// How far the limb reaches.
        reach: Meters,
    },
    /// The end joint would stand nearer the root than the limb folds.
    TooNear {
        /// How far it would stand.
        distance: Meters,
    },
    /// No swivel keeps every joint inside its range; the least excess over the ranges, rad.
    Limits {
        /// The least excess found.
        excess: Radians,
    },
    /// Something solid stands between the limb and its target.
    Blocked,
}

/// A solved limb: each joint's angles and the rotations and places they give, in the limb's own frame (the left
/// limb's unmirrored).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct LimbPose {
    /// The root ball's angles.
    pub root: Angles,
    /// The middle hinge's bend from straight.
    pub middle: Radians,
    /// The end ball's angles.
    pub end: Angles,
    /// The swivel round the root–end line, from the comfortable pole.
    pub swivel: Radians,
    /// The upper segment's rotation from its rest.
    pub upper: DQuat,
    /// The lower segment's rotation from its rest.
    pub lower: DQuat,
    /// The end segment's rotation from its rest.
    pub end_rotation: DQuat,
    /// The middle joint's place.
    pub middle_point: DVec3,
    /// The end joint's place.
    pub end_point: DVec3,
}

/// The swivel's coarse step, rad: 10°. A first pass tries the comfortable pole, then steps out from it both ways.
const COARSE: f64 = core::f64::consts::PI / 18.0;
/// The fine step tried when no coarse swivel fits, rad: 1°.
const FINE: f64 = core::f64::consts::PI / 180.0;
/// How far outside its reach a target may stand and still be met at full reach, m: rounding alone.
const ROUNDING: f64 = 1e-9;

/// `p` mirrored across the body's mid-plane (z ↦ −z).
#[must_use]
pub fn mirror_point(p: DVec3) -> DVec3 {
    DVec3::new(p.x, p.y, -p.z)
}

/// `q` mirrored across the body's mid-plane: `M R M` with `M = diag(1, 1, −1)`.
#[must_use]
pub fn mirror_rotation(q: DQuat) -> DQuat {
    DQuat::from_xyzw(-q.x, -q.y, q.z, q.w)
}

/// One swivel's solution and how far it stands outside the ranges.
struct Tried {
    pose: LimbPose,
    excess: f64,
}

impl Limb {
    /// The joint angles that put the tip at `target` on side `side`, the swivel the one nearest the comfortable
    /// pole that keeps every joint inside its range.
    ///
    /// # Errors
    ///
    /// A target out of reach or folded too near, or one no swivel reaches inside the ranges.
    pub fn solve(&self, side: Side, target: &Target) -> Result<LimbPose, Refusal> {
        let target = match side {
            Side::Right => *target,
            Side::Left => Target { tip: mirror_point(target.tip), rotation: mirror_rotation(target.rotation) },
        };
        let pose = self.solve_right(&target)?;
        Ok(match side {
            Side::Right => pose,
            Side::Left => LimbPose {
                upper: mirror_rotation(pose.upper),
                lower: mirror_rotation(pose.lower),
                end_rotation: mirror_rotation(pose.end_rotation),
                middle_point: mirror_point(pose.middle_point),
                end_point: mirror_point(pose.end_point),
                ..pose
            },
        })
    }

    fn solve_right(&self, target: &Target) -> Result<LimbPose, Refusal> {
        let (l1, l2) = (self.upper.value(), self.lower.value());
        let end = target.tip - target.rotation * self.tip;
        let raw = end.length();
        if raw > self.reach() + ROUNDING {
            return Err(Refusal::OutOfReach { distance: Meters::new(raw), reach: Meters::new(self.reach()) });
        }
        if raw < self.fold() - ROUNDING || l1 <= 0.0 || l2 <= 0.0 {
            return Err(Refusal::TooNear { distance: Meters::new(raw) });
        }
        let d = det::clamp(raw, self.fold(), self.reach());
        let n = end / raw;
        let bend =
            core::f64::consts::PI - det::acos(det::clamp((l1 * l1 + l2 * l2 - d * d) / (2.0 * l1 * l2), -1.0, 1.0));
        let cos_a = det::clamp((l1 * l1 + d * d - l2 * l2) / (2.0 * l1 * d), -1.0, 1.0);
        let sin_a = det::sqrt(det::max(1.0 - cos_a * cos_a, 0.0));
        let u = perpendicular(self.pole, n);
        let v = n.cross(u);
        let goal = DMat3::from_quat(target.rotation);
        let at = |psi: f64| self.at_swivel((n, u, v), (cos_a, sin_a), bend, (end, &goal), psi);
        let mut best: Option<Tried> = None;
        for (step, count) in [(COARSE, 18_u32), (FINE, 180_u32)] {
            for k in 0..=count {
                let base = f64::from(k) * step;
                for psi in [base, -base] {
                    let tried = at(psi);
                    if tried.excess <= 0.0 {
                        return Ok(tried.pose);
                    }
                    if best.as_ref().is_none_or(|b| tried.excess < b.excess) {
                        best = Some(tried);
                    }
                    if k == 0 {
                        break;
                    }
                }
            }
        }
        Err(Refusal::Limits { excess: Radians::new(best.map_or(f64::INFINITY, |b| b.excess)) })
    }

    /// The solution at swivel `psi`.
    fn at_swivel(
        &self,
        (n, u, v): (DVec3, DVec3, DVec3),
        (cos_a, sin_a): (f64, f64),
        bend: f64,
        (end, goal): (DVec3, &DMat3),
        psi: f64,
    ) -> Tried {
        let (s, c) = det::sin_cos(psi);
        let e = u * c + v * s;
        let a = n * cos_a + e * sin_a;
        // The axis about which a positive bend turns the upper segment's direction onto the lower's.
        let h = e.cross(n);
        let k = self.hinge.axis().z;
        let y = -a;
        let z = h * k;
        let upper = DMat3::from_cols(y.cross(z), y, z);
        let hinge = DMat3::from_rotation_z(k * bend);
        let lower = upper * hinge;
        let local = lower.transpose() * *goal;
        let root = Angles::of_matrix(&upper);
        let end_angles = Angles::of_matrix(&local);
        let middle_over = det::max(self.middle[0].value() - bend, bend - self.middle[1].value());
        let excess = det::max(det::max(root.excess(&self.root), end_angles.excess(&self.end)), middle_over);
        let pose = LimbPose {
            root,
            middle: Radians::new(bend),
            end: end_angles,
            swivel: Radians::new(psi),
            upper: DQuat::from_mat3(&upper),
            lower: DQuat::from_mat3(&lower),
            end_rotation: DQuat::from_mat3(goal),
            middle_point: a * self.upper.value(),
            end_point: end,
        };
        Tried { pose, excess }
    }

    /// The tip and the end segment's rotation for `root`, `middle` and `end` angles on side `side`.
    #[must_use]
    pub fn forward(&self, side: Side, root: &Angles, middle: Radians, end: &Angles) -> Target {
        let upper = root.rotation();
        let lower = upper * DQuat::from_rotation_z(self.hinge.axis().z * middle.value());
        let elbow = upper * DVec3::new(0.0, -self.upper.value(), 0.0);
        let wrist = elbow + lower * DVec3::new(0.0, -self.lower.value(), 0.0);
        let rotation = lower * end.rotation();
        let tip = wrist + rotation * self.tip;
        match side {
            Side::Right => Target { tip, rotation },
            Side::Left => Target { tip: mirror_point(tip), rotation: mirror_rotation(rotation) },
        }
    }
}

/// `pole` with its part along `n` taken out, normalised; any perpendicular when `pole` lies along `n`.
fn perpendicular(pole: DVec3, n: DVec3) -> DVec3 {
    let p = pole - n * pole.dot(n);
    if p.length_squared() > 1e-12 {
        return p.normalize_or(DVec3::X);
    }
    let other = if n.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
    (other - n * other.dot(n)).normalize_or(DVec3::Z)
}
