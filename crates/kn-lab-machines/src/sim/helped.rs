//! Bench 4's power steering: its keys.

use kn_stress::machines::helped::{HURRIES, Helped, Underfoot};

use super::Act;

/// The engine's speeds that `-` and `=` step through, rev/min.
const REVS: [f64; 3] = [800.0, 1_800.0, 3_500.0];
/// How fast it creeps, m/s.
const CREEPS: f64 = 1.5;

/// Does `act` to the steering and says what it did.
pub(super) fn act_helped(act: Act, h: &mut Helped, note: &mut String) {
    *note = match act {
        Act::Start => {
            h.revs = if h.revs > 0.0 { 0.0 } else { REVS[0] };
            if h.revs > 0.0 { "the engine idles" } else { "the engine is off: no pump" }.to_owned()
        }
        Act::LoadUp | Act::LoadDown => {
            let up = act == Act::LoadUp;
            let next = if up { REVS.iter().find(|r| **r > h.revs) } else { REVS.iter().rev().find(|r| **r < h.revs) };
            h.revs = next.copied().unwrap_or(h.revs);
            format!("the engine turns at {:.0} rev/min", h.revs)
        }
        Act::ShiftUp | Act::ShiftDown => {
            h.hurry =
                if act == Act::ShiftUp { (h.hurry + 1).min(HURRIES.len() - 1) } else { h.hurry.saturating_sub(1) };
            format!("the driver turns it at {:.1} rad/s", HURRIES.get(h.hurry).copied().unwrap_or(0.0))
        }
        Act::Sharing => {
            h.holds = !h.holds;
            if h.holds { "they hold it at its stop" } else { "they turn it from lock to lock" }.to_owned()
        }
        Act::Jam => {
            h.wet = !h.wet;
            if h.wet { "a puddle wets its belt" } else { "its belt is dry" }.to_owned()
        }
        Act::Nail => match h.hole() {
            0 => "its hoses are sound",
            1 => "a hose weeps",
            _ => "a hose has burst",
        }
        .to_owned(),
        Act::Soak => {
            h.ground = if h.ground == Underfoot::Dry { Underfoot::Ice } else { Underfoot::Dry };
            if h.ground == Underfoot::Ice { "it stands on ice" } else { "it stands on dry asphalt" }.to_owned()
        }
        Act::Pump => {
            h.rolls = if h.rolls > 0.0 { 0.0 } else { CREEPS };
            if h.rolls > 0.0 { "it creeps along" } else { "it stands" }.to_owned()
        }
        Act::Reset => {
            h.mend();
            "new hoses, new seals, a dry belt and a full pump".to_owned()
        }
        _ => return,
    };
}
