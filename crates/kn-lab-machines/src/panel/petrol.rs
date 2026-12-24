//! Bench 1's petrol engine on the panel.

use kn_stress::machines::petrol::PetrolStand;

use super::Tone;

pub(super) fn petrol_lines(s: &PetrolStand) -> Vec<(String, Tone)> {
    let r = s.reading();
    let bad = |b: bool| if b { Tone::Bad } else { Tone::Plain };
    let (make, fuel) = s.name();
    let (word, tone) = match (r.key, r.cranking, r.fires) {
        (false, ..) if r.rpm > 5.0 => ("running down", Tone::Busy),
        (false, ..) => ("stopped", Tone::Plain),
        (_, true, true) => ("starting", Tone::Busy),
        (_, true, false) => ("cranked, and nothing lights", Tone::Bad),
        (_, _, true) => ("running", Tone::Good),
        (_, _, false) => ("not firing", Tone::Bad),
    };
    let [water, port] = r.celsius;
    let mut out = vec![
        (format!("bench 1, {} on a dynamometer, on {fuel}", make.name()), Tone::Plain),
        (format!("{word}: {:.0} rpm, held at {:.0}; {:.0} N·m, {:.0} kW", r.rpm, s.held(), r.torque, r.power), tone),
        (
            format!(
                "throttle {:.1} % open, {:.2} bar in its intake; {:.0} % of its cylinders at work",
                100.0 * s.throttle(),
                r.intake,
                100.0 * r.working
            ),
            Tone::Plain,
        ),
        (
            format!("{:.1} kg/h of fuel, {:.1} % of its heat to the brake", r.fuel.0, 100.0 * r.fuel.1.max(0.0)),
            Tone::Plain,
        ),
        (
            if r.lambda < 10.0 {
                format!("mixture λ {:.2}, spark {:.0}° back from knock", r.lambda, r.retard)
            } else {
                "air alone goes through it, no fuel".to_owned()
            },
            bad(r.key && !(0.86..1.05).contains(&r.lambda)),
        ),
        (format!("water {water:.0} °C, gas {port:.0} °C at its ports"), Tone::Plain),
        (
            format!(
                "NOx {:.1} mg/s, {:.1} out of the pipe; unburnt fuel {:.0} mg/s, {:.0} out of the pipe",
                r.nox[0], r.nox[1], r.unburnt[0], r.unburnt[1]
            ),
            Tone::Plain,
        ),
    ];
    if let Some((celsius, aged, melted)) = r.catalyst {
        let state = if melted { ", MELTED: it chokes the pipe" } else { "" };
        let line = format!("catalyst {celsius:.0} °C, {:.1} % aged{state}", 100.0 * aged);
        out.push((line, bad(melted || celsius > 1_050.0)));
    }
    out
}
