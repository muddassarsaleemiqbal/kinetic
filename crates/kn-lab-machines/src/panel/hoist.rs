//! Bench 3's hoist on the panel.

use kn_stress::machines::hoist::Hoist;

use super::Tone;

pub(super) fn lines(h: &Hoist) -> Vec<(String, Tone)> {
    let r = h.reading();
    let (hertz, rpm, amps) = r.motor;
    let (volts, fed, burns) = r.link;
    let (height, rise) = r.load;
    let runs_away = rise < -0.4;
    vec![
        (
            format!(
                "bench 3, a hoist on a frequency drive, {:.0} kg: {}",
                h.mass(),
                if r.tripped {
                    "TRIPPED on its link's voltage: Enter"
                } else if r.braked {
                    "standing on its brake"
                } else {
                    "running"
                }
            ),
            if r.tripped { Tone::Bad } else { Tone::Good },
        ),
        (format!("{hertz:+.1} Hz, {rpm:+.0} rpm, {amps:.1} A, {:+.1} kW into the motor", r.power), Tone::Plain),
        (
            format!(
                "DC link {volts:.0} V, fed {fed:.1} kW, its resistor burns {burns:.1} kW ({:.0} kJ so far)",
                r.burnt
            ),
            if burns > 0.0 { Tone::Busy } else { Tone::Plain },
        ),
        (
            format!("load {height:.2} m up, {rise:+.2} m/s{}", if runs_away { ": IT RUNS AWAY" } else { "" }),
            if runs_away { Tone::Bad } else { Tone::Plain },
        ),
        (format!("rope {:.1} kN, {:.1} at most; last landed at {:.2} m/s", r.rope.0, r.rope.1, r.landed), Tone::Plain),
    ]
}
