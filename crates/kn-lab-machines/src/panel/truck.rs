//! The panel's lines for bench 4's truck.

use kn_couple_machines::ClutchState;
use kn_drivetrain::gearbox::Synchro;
use kn_drivetrain::shaft::Whirling;
use kn_stress::machines::truck::{NAMES, TruckReading, TruckRig};

use crate::palette::Tone;

/// Bench 4's truck: its clutch and its box.
pub(super) fn truck_lines(t: &TruckRig) -> Vec<(String, Tone)> {
    let r = t.reading();
    let name = |g: usize| NAMES.get(g).copied().unwrap_or("?");
    let gear = match r.gear {
        Synchro::Neutral => "neutral".to_owned(),
        Synchro::Syncing(g) => format!("going into {}", name(g)),
        Synchro::Engaged(g) if r.broken => format!("in {}, its teeth gone", name(g)),
        Synchro::Engaged(g) => format!("in {}", name(g)),
    };
    let (state, tone) = match r.state {
        ClutchState::Sound => ("sound", Tone::Good),
        ClutchState::Fading => ("smoking, its friction falling", Tone::Bad),
        ClutchState::Glazed => ("glazed", Tone::Busy),
        ClutchState::Spent => ("worn to its rivets", Tone::Bad),
    };
    let oil = if t.dry().facing().oil > 0.0 { ", oil on it" } else { "" };
    let clash = if r.clash > 0.0 { format!("; last clash {:.0} N·m at its input", r.clash) } else { String::new() };
    let prop = match r.prop {
        Whirling::Straight => "straight".to_owned(),
        Whirling::Shaking => format!("SHAKING, bowed {:.1} mm", 1e3 * r.bow),
        Whirling::Bent => format!("BENT, bowed {:.0} mm", 1e3 * r.bow),
        Whirling::Gone => "TORN OFF, no drive".to_owned(),
    };
    vec![
        (
            format!(
                "bench 4, 7.5 t truck on a {:.0} % hill: {:.0} km/h, {gear}{}",
                100.0 * r.hill,
                r.road,
                if r.braked { ", braked" } else { "" }
            ),
            if r.broken { Tone::Bad } else { Tone::Plain },
        ),
        (
            format!(
                "engine {:.0} rpm, {:.0} N·m, accelerator {:.0} %{}{clash}",
                r.engine_rpm,
                r.engine_torque,
                100.0 * t.accelerator(),
                if r.stalled { ", stalled" } else { "" }
            ),
            if r.stalled { Tone::Bad } else { Tone::Plain },
        ),
        (
            format!(
                "clutch {state}{oil}: face {:.0} °C, worn {:.2} of 1.50 mm a side, holds {:.0} N·m",
                r.face,
                r.worn * 1e3,
                r.holds
            ),
            tone,
        ),
        (
            format!(
                "pedal {:.0} % down{}, clamp {:.1} kN, slipping {:.0} rpm, carrying {:.0} N·m, hub twisted {:.0}°",
                100.0 * r.pedal,
                if r.riding { ", ridden" } else { "" },
                r.clamp / 1e3,
                r.slip.abs(),
                r.torque,
                r.hub.to_degrees()
            ),
            Tone::Plain,
        ),
        (
            format!(
                "prop shaft {prop}, {:.0} rpm{}",
                r.output_rpm,
                if r.bearing { "" } else { ", its centre bearing out" }
            ),
            match r.prop {
                Whirling::Straight => Tone::Plain,
                Whirling::Shaking => Tone::Busy,
                Whirling::Bent | Whirling::Gone => Tone::Bad,
            },
        ),
        brake_line(&r),
    ]
}

/// The brakes, their fluid and the retarder.
fn brake_line(r: &TruckReading) -> (String, Tone) {
    let [discs, fluid, rotors] = r.brakes;
    let held =
        r.held.map_or_else(String::new, |v| format!("held to {v:.0} km/h with {:.0} % of them; ", 100.0 * r.foot));
    let boiled = if r.boiled { "BOILED, no pedal" } else { "" };
    let line = format!(
        "brakes {held}discs {discs:.0} °C, fluid {fluid:.0} °C {boiled}; retarder {:.0} N·m, {rotors:.0} °C",
        r.retarded
    );
    let tone = if r.boiled {
        Tone::Bad
    } else if discs > 300.0 {
        Tone::Busy
    } else {
        Tone::Plain
    };
    (line, tone)
}
