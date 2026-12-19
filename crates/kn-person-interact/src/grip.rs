//! What a hand can pull, turn and hold, and the rendered hand's pose (`person-motion-interaction.md` §2.2, §3.2).
//!
//! A gripped control is moved through a bounded row between the hand and the control, its force capped at what a
//! hand can give: about 120–180 N for one hand pulling a lever seated, 80–120 N tangential on a steering rim per
//! hand (ISO 11228; NASA-STD-3001 Vol. 2's hand and arm strength, as the design gives them), and a hold that bears
//! the body is capped at the hand's pull-off strength, about 450–650 N dry, up to 45 % less wet or icy. The caps
//! here are each band's middle and scale with the hand's fresh share (fatigue, `kn-person-physio`'s later).

use kn_units::{Meters, Newtons};

/// One hand's lever pull, seated, fresh: the middle of §2.2's 120–180 N.
pub const LEVER: Newtons = Newtons::new(150.0);
/// One hand's tangential force on a steering rim, fresh: the middle of §2.2's 80–120 N.
pub const RIM: Newtons = Newtons::new(100.0);
/// One hand's pull-off strength on a dry rung or rail: the middle of §3.2's 450–650 N.
pub const PULL_OFF: Newtons = Newtons::new(550.0);
/// One index fingertip's push on a button, fresh (estimate, `docs/decisions.md` §430: the design gives no band; a
/// push button resists 2.8–11 N under the fingertip (MIL-STD-1472H, push buttons), and this is a few times the most).
pub const INDEX_PUSH: Newtons = Newtons::new(40.0);
/// The most a wet or icy hold takes off the pull-off strength (§3.2's 45 %).
pub const WET_LOSS: f64 = 0.45;
/// The climb assist's raised cap (§3.2's "for example 1.5×").
pub const ASSIST_CAP: f64 = 1.5;

/// What a hand does on a control.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Preset {
    /// Wrapped round a rim, bar or rung.
    PowerWrap,
    /// A pistol grip on a stick.
    PistolGrip,
    /// A fingertip pressing a button or a screen.
    IndexPress,
    /// Thumb and index flicking a toggle.
    PinchFlick,
    /// Thumb and fingers turning a knob.
    PinchTurn,
    /// Fingers hooked round a door handle.
    HookGrip,
    /// Holding a tool, its tip on a port.
    ToolHold,
}

/// The rendered hand's pose (§2.2's procedural finger pose): the physical hand is one rigid segment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct HandPose {
    /// What the hand does.
    pub preset: Preset,
    /// The gripped diameter, mm.
    pub diameter_mm: u8,
    /// How far the fingers close, of 255.
    pub closure: u8,
    /// The thumb's opposition, of 255.
    pub thumb: u8,
    /// The index finger's extension, of 255.
    pub index: u8,
}

impl HandPose {
    /// The pose for `preset` round a part of diameter `diameter` (clamped to 0–255 mm).
    #[must_use]
    pub fn round(preset: Preset, diameter: Meters) -> Self {
        let mm = kn_math::det::clamp(diameter.value() * 1000.0, 0.0, 255.0);
        let diameter_mm = (0_u8..=255).find(|d| f64::from(*d) + 0.5 > mm).unwrap_or(255);
        let (closure, thumb, index) = match preset {
            Preset::PowerWrap | Preset::PistolGrip | Preset::HookGrip | Preset::ToolHold => {
                // Thinner closes further: a 25 mm rung nearly shut, a 60 mm one half.
                let shut = kn_math::det::clamp(1.0 - (mm - 20.0) / 80.0, 0.3, 1.0);
                (fraction(shut), 200, if preset == Preset::ToolHold { 120 } else { 40 })
            }
            Preset::IndexPress => (fraction(0.8), 80, 255),
            Preset::PinchFlick | Preset::PinchTurn => (fraction(0.5), 230, 150),
        };
        Self { preset, diameter_mm, closure, thumb, index }
    }
}

/// `x` (0 to 1) as a share of 255.
fn fraction(x: f64) -> u8 {
    let v = kn_math::det::clamp(x, 0.0, 1.0) * 255.0;
    (0_u8..=255).find(|d| f64::from(*d) + 0.5 > v).unwrap_or(255)
}

/// A hold's pull-off cap: [`PULL_OFF`] scaled by the hand's fresh share `fresh` (0 to 1), less [`WET_LOSS`] times
/// `wet` (0 dry to 1 wet or icy), and with the assist on, raised by [`ASSIST_CAP`] with half the wet loss.
#[must_use]
pub fn pull_off(fresh: f64, wet: f64, assist: bool) -> Newtons {
    let wet = kn_math::det::clamp(wet, 0.0, 1.0);
    let fresh = kn_math::det::clamp(fresh, 0.0, 1.0);
    let (raise, loss) = if assist { (ASSIST_CAP, 0.5 * WET_LOSS) } else { (1.0, WET_LOSS) };
    Newtons::new(PULL_OFF.value() * fresh * raise * (1.0 - loss * wet))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The caps: dry 550 N, icy 302.5 N, the assist's icy 639.4 N; a 25 mm rung's power wrap nearly shut.
    #[test]
    fn caps_and_poses() {
        assert!((pull_off(1.0, 0.0, false).value() - 550.0).abs() < 1e-9);
        assert!((pull_off(1.0, 1.0, false).value() - 302.5).abs() < 1e-9);
        assert!((pull_off(1.0, 1.0, true).value() - 639.375).abs() < 1e-9);
        let rung = HandPose::round(Preset::PowerWrap, Meters::new(0.025));
        assert_eq!(rung.diameter_mm, 25);
        assert!(rung.closure > 230);
        assert!(core::mem::size_of::<HandPose>() <= 12);
    }
}
