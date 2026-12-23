//! Bench 4's four-wheel drive on the panel.

use kn_stress::machines::offroad::{Case, Offroad};

use super::Tone;

/// How much faster than the road a wheel turns that spins, m/s.
const SPINS: f64 = 0.8;

pub(super) fn lines(o: &Offroad) -> Vec<(String, Tone)> {
    let r = o.reading();
    let (case, ground, slope) = o.setting();
    let (speed, at, here) = r.going;
    let (rpm, torque, stands) = r.engine;
    let (range, four) = r.case;
    let [rear, front] = r.axles;
    let name = match case {
        Case::PartTime => "part-time",
        Case::FullTime => "full-time",
        Case::Uneven => "full-time 60:40",
    };
    let range = match range {
        Some(true) => "low",
        Some(false) => "high",
        None => "NEUTRAL, waiting for its dogs",
    };
    let fights = four && rear * front < 0.0 && rear.abs().min(front.abs()) > 400.0;
    let wheel = |name: &str, load: f64, spin: f64| {
        let does = if load < 0.05 { "HANGS" } else { "stands" };
        (
            format!("{name} {does} under {load:.1} kN, {spin:+.1} m/s of slip"),
            if spin.abs() > SPINS { Tone::Bad } else { Tone::Plain },
        )
    };
    let mut out = vec![
        (
            format!("bench 4, a four-wheel drive ({name}) on {}, a {:.0} % hill", ground.name(), 100.0 * slope),
            Tone::Plain,
        ),
        (format!("{speed:.1} km/h, {at:.0} m on, {:.0} % here; asked {:.1}", 100.0 * here, 3.6 * o.aim()), Tone::Plain),
        (
            if stands {
                "ITS ENGINE HAS STALLED: Enter".to_owned()
            } else {
                format!("engine {rpm:.0} rpm, {torque:.0} N·m")
            },
            if stands { Tone::Bad } else { Tone::Good },
        ),
        (
            format!(
                "{range} range, front {}, rear axle {}",
                if four { "locked to the rear" } else { "not locked" },
                if o.locked() { "locked" } else { "open" }
            ),
            Tone::Plain,
        ),
        (
            format!(
                "axles: rear {rear:.0} N·m, front {front:.0}{}",
                if fights { ": WOUND UP against each other" } else { "" }
            ),
            if fights { Tone::Bad } else { Tone::Plain },
        ),
    ];
    let names = ["front left", "front right", "rear left", "rear right"];
    out.extend(names.iter().zip(r.loads).zip(r.spins).map(|((n, load), spin)| wheel(n, load, spin)));
    out
}
