//! The boot's sole as the terrain sees it (`person-body-balance.md` §2.4): four points, heel, the ball's two sides
//! and the toe, on a 0.275 m × 0.105 m sole with 8 mm lugs, and the pressure a share of the weight puts on it.
//!
//! The terrain's patch query takes the four points and the sole's size; the coupling crate turns the pressure into
//! sinkage through the soil's own Bekker–Reece law.

use kn_math::DVec3;
use kn_person_body::Layout;
use kn_person_body::skeleton::Side;

/// The boot's length over the stature: 0.275 m at 1.755 m (§2.4).
const LENGTH: f64 = 0.275 / 1.755;
/// The lugs' height, m (§2.4).
pub const GROUSER: f64 = 0.008;
/// Where the four points lie along the sole from the heel, over its length: estimate (`docs/decisions.md` §343).
const HEEL_AT: f64 = 0.12;
const BALL_AT: f64 = 0.72;
const TOE_AT: f64 = 0.95;
/// How far the ball's points lie either side of the sole's middle, over its width: estimate.
const BALL_SPREAD: f64 = 0.35;

/// The four points of the sole.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SolePoint {
    /// Under the heel.
    Heel,
    /// Under the ball, the big toe's side.
    BallMedial,
    /// Under the ball, the little toe's side.
    BallLateral,
    /// Under the toe.
    Toe,
}

/// A boot's sole.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BootSole {
    /// Heel to toe, m.
    pub length: f64,
    /// Across, m.
    pub width: f64,
    /// How far the heel lies behind the ankle, m.
    pub heel: f64,
}

impl BootSole {
    /// The boot for `layout`'s build.
    #[must_use]
    pub fn of(layout: &Layout) -> Self {
        let h = layout.build.stature().value();
        Self { length: LENGTH * h, width: layout.sole().1.value(), heel: layout.heel_behind_ankle().value() }
    }

    /// The sole's area, m².
    #[must_use]
    pub fn area(&self) -> f64 {
        self.length * self.width
    }

    /// The mean pressure under the sole carrying `load` N, Pa.
    #[must_use]
    pub fn pressure(&self, load: f64) -> f64 {
        let a = self.area();
        if a > 0.0 { load / a } else { 0.0 }
    }

    /// The point `point` of the `side` boot in the foot's own frame: from the ankle projected onto the sole, x
    /// forward, z to the right.
    #[must_use]
    pub fn point(&self, point: SolePoint, side: Side) -> DVec3 {
        let along = |f: f64| f * self.length - self.heel;
        // Medial is towards the body's middle: +z on the left foot, −z on the right.
        let medial = -side.sign() * BALL_SPREAD * self.width;
        match point {
            SolePoint::Heel => DVec3::new(along(HEEL_AT), 0.0, 0.0),
            SolePoint::BallMedial => DVec3::new(along(BALL_AT), 0.0, medial),
            SolePoint::BallLateral => DVec3::new(along(BALL_AT), 0.0, -medial),
            SolePoint::Toe => DVec3::new(along(TOE_AT), 0.0, 0.0),
        }
    }

    /// The four points, heel first.
    #[must_use]
    pub fn points(&self, side: Side) -> [DVec3; 4] {
        [SolePoint::Heel, SolePoint::BallMedial, SolePoint::BallLateral, SolePoint::Toe].map(|p| self.point(p, side))
    }
}

#[cfg(test)]
mod tests {
    use kn_person_body::skeleton::Side;
    use kn_person_body::{Build, Layout};

    use super::*;
    use crate::lipm::G;

    /// The reference boot is 0.275 m × 0.105 m; one leg carrying 80 kg presses about 27 kPa (§2.4's ≈ 26.7 kPa);
    /// the points lie inside the sole, the ball's medial point towards the body's middle.
    #[test]
    fn boot_sole() {
        let l = Layout::standing(Build::REFERENCE);
        let s = BootSole::of(&l);
        assert!((s.length - 0.275).abs() < 1e-12 && (s.width - 0.105).abs() < 1e-3, "{s:?}");
        let p = s.pressure(80.0 * G);
        assert!((p - 26_700.0).abs() / 26_700.0 < 0.03, "{p}");
        for side in [Side::Left, Side::Right] {
            for q in s.points(side) {
                assert!(q.x >= -s.heel && q.x <= s.length - s.heel && q.z.abs() <= 0.5 * s.width, "{q}");
            }
            assert!(s.point(SolePoint::BallMedial, side).z * side.sign() < 0.0);
        }
    }
}
