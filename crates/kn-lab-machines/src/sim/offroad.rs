//! Bench 4's four-wheel drive: its keys.

use kn_stress::machines::offroad::{Case, Ground, Offroad};

use super::Act;

/// What the speeds its driver is told to hold go up and down by, m/s, and the most.
const PACE: (f64, f64) = (0.5, 5.0);
/// What the hill's slope goes up and down by, and the most.
const STEEPER: (f64, f64) = (0.06, 0.54);

/// Does `act` to the four-wheel drive and says what it did.
pub(super) fn act_offroad(act: Act, o: &mut Offroad, note: &mut String) {
    let (case, ground, slope) = o.setting();
    let anew = |o: &mut Offroad, case: Case, ground: Ground, slope: f64| {
        if let Some(new) = Offroad::new(case, ground, slope) {
            *o = new;
        }
    };
    let said = match act {
        Act::LoadUp | Act::LoadDown => {
            let by = if act == Act::LoadUp { PACE.0 } else { -PACE.0 };
            o.go((o.aim() + by).min(PACE.1));
            if o.aim() > 0.0 { format!("go at {:.1} km/h", 3.6 * o.aim()) } else { "stop".to_owned() }
        }
        Act::Colder | Act::Warmer => {
            let way = if act == Act::Colder { 0.5 } else { -0.5 };
            o.steer(o.wheel() + way);
            match o.wheel() {
                w if w > 0.0 => "steered left",
                w if w < 0.0 => "steered right",
                _ => "straight on",
            }
            .to_owned()
        }
        Act::Pump => {
            let on = !o.reading().case.1;
            o.four(on);
            if on { "all four wheels driven together" } else { "its front axle let go" }.to_owned()
        }
        Act::Sharing => {
            let on = o.reading().case.0 != Some(true);
            match (o.low(on), on) {
                (false, _) => "a full-time case has no low range",
                (true, true) => "low range, once its shafts turn together",
                (true, false) => "high range, once its shafts turn together",
            }
            .to_owned()
        }
        Act::Jam => {
            o.lock(!o.locked());
            if o.locked() { "the rear axle is locked" } else { "the rear axle is open" }.to_owned()
        }
        Act::Start => {
            o.start();
            "the starter turns".to_owned()
        }
        Act::ShiftUp | Act::ShiftDown => {
            let by = if act == Act::ShiftUp { STEEPER.0 } else { -STEEPER.0 };
            let to = (slope + by).clamp(0.0, STEEPER.1);
            anew(o, case, ground, to);
            format!("at the foot of a {:.0} % hill", 100.0 * to)
        }
        Act::Nail => {
            let at = Ground::ALL.iter().position(|g| *g == ground).unwrap_or(0);
            let next = Ground::ALL.get((at + 1) % Ground::ALL.len()).copied().unwrap_or_default();
            anew(o, case, next, slope);
            next.name().to_owned()
        }
        Act::Unplug => {
            let (to, name) = match case {
                Case::PartTime => (Case::FullTime, "a full-time case: a differential with a viscous coupling"),
                Case::FullTime => {
                    (Case::Uneven, "a full-time case: a planetary differential, 60 % to the rear, with a lock")
                }
                Case::Uneven => (Case::PartTime, "a part-time case with a low range"),
            };
            anew(o, to, ground, slope);
            name.to_owned()
        }
        _ => return,
    };
    *note = said;
}
