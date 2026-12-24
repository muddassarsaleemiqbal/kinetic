//! Bench 4's cab on a winter night on the panel.

use kn_couple_machines::{Firing, HeaterFault};
use kn_stress::machines::night::NightCab;

use super::Tone;

pub(super) fn night_lines(c: &NightCab) -> Vec<(String, Tone)> {
    let r = c.reading();
    let warn = |bad: bool| if bad { Tone::Bad } else { Tone::Plain };
    let air = r.within.air.to_celsius();
    let doing = match r.firing {
        (_, Some(HeaterFault::NoFlame)) => ("LOCKED OUT: no flame came in three tries", Tone::Bad),
        (_, Some(HeaterFault::TooHot)) => ("STOPPED: its casting grew too hot", Tone::Bad),
        (_, Some(HeaterFault::LowVolts)) => ("STOPPED: its batteries sagged", Tone::Bad),
        (Firing::Off, _) => ("off", Tone::Plain),
        (Firing::Clearing, _) => ("its fan clears its burner", Tone::Busy),
        (Firing::Glowing, _) => ("its pin glows", Tone::Busy),
        (Firing::Lighting, _) => ("its fuel ticks in, its pin glows", Tone::Busy),
        (Firing::Burning, _) => ("it burns", Tone::Good),
        (Firing::Cooling, _) => ("its fan runs on", Tone::Plain),
    };
    let [burner, casting] = r.hot;
    let (volts, charge) = r.battery;
    let (mist, sees) = r.within.mist;
    vec![
        (
            format!(
                "bench 4, a driver asleep at -15 \u{b0}C, their engine off; 20 times as fast as time, {:.1} h",
                r.time / 3_600.0
            ),
            Tone::Good,
        ),
        (format!("the cab is at {air:.1} \u{b0}C, its thermostat at {:.0}", c.set), warn(air < 5.0)),
        (format!("the heater: {}", doing.0), doing.1),
        (
            format!(
                "gives {:.2} kW, {:.0} % of its fuel's heat; burner {burner:.0} \u{b0}C, casting {casting:.0}",
                1e-3 * r.gives.heat.value(),
                100.0 * r.gives.share
            ),
            Tone::Plain,
        ),
        (
            format!(
                "{:.1} g of soot leave it {:.2} of the air it needs; {:.2} L burnt",
                r.soot, r.gives.excess, r.burnt
            ),
            warn(r.soot > 20.0),
        ),
        (
            format!(
                "batteries {volts:.1} V, {:.0} % full{}; the heater draws {:.0} W",
                100.0 * charge,
                if r.frozen { ", their acid FROZEN" } else { "" },
                r.gives.draws.value()
            ),
            warn(volts < 22.0),
        ),
        (
            format!("{:.0} g/m\u{b2} on its glass, {:.0} % of the view clear", 1e3 * mist.value(), 100.0 * sees),
            warn(sees < 0.5),
        ),
    ]
}
