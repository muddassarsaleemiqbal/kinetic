//! Bench 4's bucket elevator on the panel.

use kn_stress::machines::elevator::Elevator;

use super::Tone;

pub(super) fn elevator_lines(e: &Elevator) -> Vec<(String, Tone)> {
    let r = e.reading();
    let (over, up, boot) = r.grain;
    let (rpm, amps, heat, tripped) = r.motor;
    let (head, belt, rubs) = r.belt;
    let (pull, keeps, needs) = r.chain;
    let (longer, done) = e.chain().stretch();
    let (jumps, snapped) = e.chain().harm();
    let (backstop, guard) = e.guards();
    let (dust, celsius) = e.casing().dust();
    let warn = |bad: bool| if bad { Tone::Bad } else { Tone::Plain };
    vec![
        (
            format!("bench 4, a grain elevator, 22 m: {over:.0} t/h over its head"),
            if snapped || tripped || r.stopped { Tone::Bad } else { Tone::Good },
        ),
        (format!("{up:.0} kg on its rising leg, {boot:.0} kg in its boot"), warn(boot > 80.0)),
        (
            format!(
                "motor {rpm:.0} rpm, {amps:.1} A, relay {:.0} %{}",
                100.0 * heat,
                if tripped {
                    ", TRIPPED"
                } else if r.stopped {
                    ", STOPPED by its motion switch"
                } else {
                    ""
                }
            ),
            warn(tripped || r.stopped),
        ),
        (
            if rubs > 500.0 {
                format!("belt {belt:.2} m/s, its pulley RUBS on it with {:.1} kW", 1e-3 * rubs)
            } else {
                format!("belt {belt:.2} m/s, head shaft {head:.0} rpm")
            },
            warn(rubs > 500.0 || belt < -0.01),
        ),
        (
            if snapped {
                "its chain HAS SNAPPED".to_owned()
            } else {
                format!("chain pulls {:.1} kN, its slack side {keeps:.0} N of the {needs:.0} N it needs", 1e-3 * pull)
            },
            warn(snapped || needs > keeps),
        ),
        (
            format!(
                "{:.2} % longer (done at {:.1}), {:.0} h, {}, jumped {jumps} teeth",
                100.0 * longer,
                100.0 * done.min(0.03),
                r.hours,
                if e.chain().oiled { "oiled" } else { "DRY" }
            ),
            warn(longer > 0.02 || jumps > 0),
        ),
        (
            format!(
                "backstop {}, motion switch {}",
                if backstop { "on" } else { "OFF" },
                if guard { "works" } else { "BRIDGED" }
            ),
            warn(!backstop || !guard),
        ),
        (
            match e.casing().blast() {
                Some((most, true)) => format!("ITS DUST HAS GONE OFF and burst its casing at {:.2} bar", 1e-5 * most),
                Some((most, false)) => format!("ITS DUST HAS GONE OFF: its panels kept it to {:.2} bar", 1e-5 * most),
                None => format!(
                    "{dust:.0} g of dust to the cubic metre in its casing, 60 burn; its lagging at {celsius:.0} °C{}{}",
                    if e.casing().panels { "" } else { ", NO panels" },
                    if e.casing().drawn { ", a fan on" } else { "" }
                ),
            },
            warn(e.casing().blast().is_some() || (dust > 60.0 && celsius > 150.0)),
        ),
    ]
}
