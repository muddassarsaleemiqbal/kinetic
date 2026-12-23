//! Bench 9: a laden articulated hauler down a long hill (`kn_stress::traction::bench::haul`), and what its driver has in hand.

use kn_stress::traction::bench::haul::{Haul, Setting};

use super::Act;
use crate::palette::Tone;

/// Physics steps in a 60 fps frame.
const STEPS: u32 = 4;
/// The speeds he holds, m/s: a key's step, the least and the most.
const SPEEDS: [f64; 3] = [1.5, 0.0, 12.0];
/// Set up first; and its axles' oil from a night out and from a day's work, °C.
pub(crate) const FIRST: Setting = Setting { speed: 9.0, warm: WORKED };
const COLD: f64 = 20.0;
const WORKED: f64 = 110.0;

/// Does what a key asks; returns whether the bench must be built again.
pub(super) fn act(act: Act, rig: &mut Haul, set: &mut Setting) -> bool {
    let mut hands = rig.hands();
    let [by, least, most] = SPEEDS;
    match act {
        Act::Next => {
            set.warm = if set.warm > COLD { COLD } else { WORKED };
            return true;
        }
        Act::Less => hands.speed = (hands.speed - by).max(least),
        Act::More => hands.speed = (hands.speed + by).min(most),
        Act::Ground => hands.retards = !hands.retards,
        Act::Puncture => hands.parks = !hands.parks,
        Act::Check => hands.off = !hands.off,
        _ => {}
    }
    rig.take(hands);
    false
}

/// One 60 fps frame. True once it is over and must start again.
pub(super) fn frame(rig: &mut Haul) -> bool {
    (0..STEPS).fold(false, |over, _| rig.step() || over)
}

/// What it does.
pub(crate) fn lines(rig: &Haul) -> Vec<(String, Tone)> {
    let (hands, r) = (rig.hands(), rig.panel());
    let on = |is: bool| if is { "on" } else { "off" };
    let [a, b, c] = r.oil;
    let [front, rear] = r.brakes.stored;
    let plain = |s: String| (s, Tone::Plain);
    let hot = if r.warns { Tone::Bad } else { Tone::Plain };
    let low = if r.brakes.warns { Tone::Bad } else { Tone::Plain };
    vec![
        plain("bench 9, a 44 t articulated hauler down a haul road of one in ten".to_owned()),
        plain(format!(
            "{:.0} km/h, asked {:.0}; engine {} at {:.0} rpm, its water {:.0} °C",
            3.6 * rig.going(),
            3.6 * hands.speed,
            on(!hands.off),
            r.rpm,
            r.water
        )),
        plain(format!("retarder {}, {:.0} kW; brakes {:.0} kW", on(hands.retards), r.retarder, r.braked)),
        (
            format!(
                "axles' oil {a:.0}, {b:.0} and {c:.0} °C{}",
                if r.warns { "; TOO HOT, take a lower speed or the retarder" } else { "" }
            ),
            hot,
        ),
        (
            format!(
                "brake oil stored at {front:.0} and {rear:.0} bar; the parking brake is {}",
                on(r.brakes.parks > 1_000.0)
            ),
            low,
        ),
    ]
}
