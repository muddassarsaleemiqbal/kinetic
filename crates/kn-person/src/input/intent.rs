//! What the input asks of the body this step.

use kn_math::DVec3;
use kn_units::{Meters, MetersPerSecond};

use super::{Buttons, Look, PersonInput};

/// The paces (§2.3): slow 0.7 m/s for precision, walk 1.4 m/s, jog 2.4 m/s; `Shift` sprints at 5.2 m/s whatever
/// the pace.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum Pace {
    /// Slow and precise, 0.7 m/s.
    Slow,
    /// Walking, 1.4 m/s: the default (`docs/decisions.md` §465).
    #[default]
    Walk,
    /// Jogging, 2.4 m/s.
    Jog,
}

/// The sprint's speed, m/s.
const SPRINT: f64 = 5.2;
/// The eye's height standing and crouched for the reference build, m (§2.3).
const EYE_STANDING: f64 = 1.64;
/// Crouched.
const EYE_CROUCHED: f64 = 1.02;

impl Pace {
    /// The pace's speed.
    #[must_use]
    pub fn speed(self) -> MetersPerSecond {
        MetersPerSecond::new(match self {
            Self::Slow => 0.7,
            Self::Walk => 1.4,
            Self::Jog => 2.4,
        })
    }

    /// The pace after `notches` of the wheel, up faster, held at either end.
    #[must_use]
    pub fn stepped(self, notches: i16) -> Self {
        let order = [Self::Slow, Self::Walk, Self::Jog];
        let at = order.iter().position(|p| *p == self).unwrap_or(1);
        let at = i64::try_from(at).unwrap_or(1) + i64::from(notches);
        let at = usize::try_from(at.clamp(0, 2)).unwrap_or(1);
        order.get(at).copied().unwrap_or(Self::Walk)
    }
}

/// What one step's input asks of the body: the balance controller's commanded velocity (§2.3: updated on the very
/// next 240 Hz step), the posture's switches and the hands' actions.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Intent {
    /// The commanded velocity over the ground.
    pub velocity: DVec3,
    /// Crouching: slow, the eye lowered.
    pub crouch: bool,
    /// Jump or vault.
    pub jump: bool,
    /// Interact with what is aimed at.
    pub interact: bool,
    /// Press, toggle or grab the aimed control.
    pub primary: bool,
    /// Hold the precision-inspect zoom.
    pub inspect: bool,
    /// The eye's height over the feet for the reference build.
    pub eye_height: Meters,
}

impl Intent {
    /// The intent of `input` for a person looking along `look` at `pace`, no faster than `top_speed` (fatigue's
    /// limit, `kn_person_physio::fatigue::Effects`): the movement axes turned by the look's yaw, their length held
    /// to 1, at the pace's speed or the sprint's; crouched, at the slow pace at most (estimate, §465).
    #[must_use]
    pub fn of(input: &PersonInput, look: Look, pace: Pace, top_speed: MetersPerSecond) -> Self {
        let b = input.buttons;
        let crouch = b.holds(Buttons::CROUCH);
        let [right, forward] = input.move_axes;
        let mut dir = look.forward() * forward + look.right() * right;
        let len = dir.length();
        if len > 1.0 {
            dir /= len;
        }
        let mut speed = if b.holds(Buttons::SPRINT) && !crouch { SPRINT } else { pace.speed().value() };
        if crouch {
            speed = speed.min(Pace::Slow.speed().value());
        }
        speed = speed.min(top_speed.value().max(0.0));
        Self {
            velocity: dir * speed,
            crouch,
            jump: b.holds(Buttons::JUMP),
            interact: b.holds(Buttons::INTERACT),
            primary: b.holds(Buttons::PRIMARY),
            inspect: b.holds(Buttons::SECONDARY),
            eye_height: Meters::new(if crouch { EYE_CROUCHED } else { EYE_STANDING }),
        }
    }
}
