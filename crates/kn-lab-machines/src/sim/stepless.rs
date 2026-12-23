//! Bench 4's stepless tractor box: its keys.

use kn_stress::machines::hydro::split::SplitRig;

use super::Act;

/// The most load its keys put on, N·m, and the output's speed over the engine's by which the lever steps.
pub(crate) const MOST: f64 = 800.0;
const LEVER: f64 = 0.25;

/// Does `act` to the box and says what it did.
pub(super) fn act_stepless(act: Act, s: &mut SplitRig, note: &mut String) {
    *note = match act {
        Act::ShiftUp | Act::ShiftDown => {
            let by = if act == Act::ShiftUp { LEVER } else { -LEVER };
            s.ask(s.asked() + by);
            format!("the lever asks for {:.2} of the engine's speed", s.asked())
        }
        Act::Start => {
            let goes = s.asked() > 0.0;
            s.ask(if goes { 0.0 } else { 1.5 });
            if goes { "the lever is at a stand: the box holds it there" } else { "the lever is well forward" }
                .to_owned()
        }
        Act::LoadUp | Act::LoadDown => {
            let by = if act == Act::LoadUp { 0.1 } else { -0.1 };
            s.set_load((s.load() + by * MOST).clamp(0.0, MOST));
            format!("{:.0} N m hold its output back", s.load())
        }
        _ => return,
    };
}
