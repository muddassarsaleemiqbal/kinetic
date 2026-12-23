//! Bench 4's log splitter, its backhoe loader and its tail lift on the panel.

use kn_stress::machines::backhoe::{Backhoe, BackhoeReading, Function};
use kn_stress::machines::splitter::Splitter;
use kn_stress::machines::tail_lift::TailLift;

use super::Tone;

pub(super) fn splitter_lines(s: &Splitter) -> Vec<(String, Tone)> {
    let r = s.reading();
    let (rpm, amps, heat, tripped) = r.motor;
    let (line, large, let_go) = r.oil;
    let (at, speed, push) = r.ram;
    let (deep, crack) = r.log;
    let (code, drop, round, up) = r.filter;
    let (gaps, full) = r.gears;
    let motor = if tripped {
        "TRIPPED: Enter resets it"
    } else if s.on() && rpm < 1_000.0 {
        "STALLING"
    } else if s.on() {
        "on"
    } else {
        "off"
    };
    let bad = tripped || (s.on() && rpm < 1_000.0);
    vec![
        (
            format!("bench 4, a log splitter: motor {motor}, {rpm:.0} rpm, {amps:.1} A, relay {:.0} %", 100.0 * heat),
            if bad { Tone::Bad } else { Tone::Good },
        ),
        (
            format!(
                "line {line:.0} bar; the large gear {}",
                if let_go { format!("let go at {large:.0} bar") } else { "pushes too".to_owned() }
            ),
            if let_go { Tone::Busy } else { Tone::Plain },
        ),
        (
            format!(
                "{} spool {:+.2}, its oil pulls it shut with {:.0} N",
                if s.button() { "solenoid valve's" } else { "lever's" },
                r.spool.0,
                r.spool.1
            ),
            if s.button() && r.spool.1 > 30.0 { Tone::Busy } else { Tone::Plain },
        ),
        (format!("ram {:.0} mm out, {:.0} mm/s, pushing {push:.0} kN", 1e3 * at, 1e3 * speed), Tone::Plain),
        (
            format!(
                "{}: {}, wedge {:.0} mm in, crack {:.0} mm ahead, took {:.0} kN",
                s.wooden().name(),
                if r.split { "IN TWO" } else { "whole" },
                1e3 * deep,
                1e3 * crack,
                r.most
            ),
            if r.split { Tone::Good } else { Tone::Plain },
        ),
        (
            format!(
                "oil {}/{}/{} (ISO 4406); filter {drop:.1} bar{}, {:.0} % goes round it",
                code[0],
                code[1],
                code[2],
                if up { ", ITS RED BUTTON UP" } else { "" },
                100.0 * round
            ),
            if up || code[1] > 21 { Tone::Bad } else { Tone::Plain },
        ),
        (
            format!(
                "pump's gaps {:.2} and {:.2} of new, {}",
                gaps[0],
                gaps[1],
                if full < 0.9 { format!("RATTLES: draws {:.0} % oil", 100.0 * full) } else { "draws full".to_owned() }
            ),
            if full < 0.9 || gaps[1] > 1.4 { Tone::Bad } else { Tone::Plain },
        ),
        (
            format!("{}: its oil is at {:.0} °C and {:.0} mm²/s", s.site().name(), r.warm.0, r.warm.1),
            if r.warm.0 > 82.0 || r.warm.1 > 860.0 { Tone::Bad } else { Tone::Plain },
        ),
        (format!("{} logs split", r.done), Tone::Plain),
    ]
}

/// What its fuel system shows: what is left, what reaches the engine, the rail, and what is wrong with it.
fn fuel_line(r: &BackhoeReading) -> (String, Tone) {
    let (left, share, rail) = r.fuel;
    let (clogged, pump, cold) = r.fuel_faults;
    let mut why = Vec::new();
    if clogged > 0.0 {
        why.push(format!("filter {:.0} % clogged", 100.0 * clogged));
    }
    if !pump {
        why.push("LIFT PUMP DEAD".to_owned());
    }
    if cold {
        why.push("a cold morning".to_owned());
    }
    if left < 1.0 {
        why.push("TANK DRY".to_owned());
    }
    let (gauge, water, capped) = r.fuel_tank;
    if capped {
        why.push(format!("CAP BLOCKED, tank {gauge:+.0} mbar"));
    }
    if water > 0.0 {
        why.push(format!("{water:.0} mL of water under the fuel"));
    }
    let (pours, clicked, spilled) = r.fill;
    if pours > 0.0 {
        why.push(format!("filling at {pours:.0} L/min"));
    } else if clicked {
        why.push("the nozzle has clicked off".to_owned());
    }
    if spilled > 0.01 {
        why.push(format!("SPILLED {spilled:.1} L"));
    }
    let note = if why.is_empty() { String::new() } else { format!("; {}", why.join(", ")) };
    let text = format!("fuel: {left:.0} L, {:.0} % of what it asks for, rail {rail:.0} bar{note}", 100.0 * share);
    (text, if share < 0.5 { Tone::Bad } else { Tone::Plain })
}

/// What its electrics show: the bus, what the starter draws, the battery's charge and the alternator's ripple.
fn wires_line(r: &BackhoeReading) -> (String, Tone) {
    let (volts, amps, charge, ripple) = r.electric;
    let mut note = format!("electrics: {volts:.1} V, battery {:.0} %", 100.0 * charge);
    if amps > 1.0 {
        note.push_str(&format!(", STARTER {amps:.0} A"));
    }
    if ripple > 50.0 {
        note.push_str(&format!(", RIPPLE {ripple:.0} A: a diode is open"));
    } else if ripple > 0.0 {
        note.push_str(&format!(", ripple {ripple:.0} A"));
    }
    (note, if volts < 11.0 || ripple > 50.0 { Tone::Bad } else { Tone::Plain })
}

/// What its oil shows: the gallery, what is in the sump, and its filter.
fn oil_line(r: &BackhoeReading) -> (String, Tone) {
    let (gallery, sump, clogged) = r.oil;
    let note = if clogged > 0.0 { format!("; oil filter {:.0} % clogged", 100.0 * clogged) } else { String::new() };
    let text = format!("oil: gallery {gallery:.1} bar, sump {sump:.1} L{note}");
    (text, if gallery < 1.5 { Tone::Bad } else { Tone::Plain })
}

/// What its cooling shows: the block, the water leaving it, the fan, and what is wrong with it.
fn water_line(r: &BackhoeReading) -> (String, Tone) {
    let (block, water, fan) = r.water;
    let (belt, stuck, covered) = r.water_faults;
    let mut why = Vec::new();
    if !belt {
        why.push("FAN BELT GONE".to_owned());
    }
    if let Some(at) = stuck {
        why.push(format!("thermostat stuck {:.0} % open", 100.0 * at));
    }
    if covered > 0.0 {
        why.push(format!("core {:.0} % covered", 100.0 * covered));
    }
    let note = if why.is_empty() { String::new() } else { format!("; {}", why.join(", ")) };
    let text = format!("cooling: block {block:.0} °C, water {water:.0} °C, fan {fan:.0} rpm{note}");
    (text, if block > 100.0 { Tone::Bad } else { Tone::Plain })
}

pub(super) fn backhoe_lines(b: &Backhoe) -> Vec<(String, Tone)> {
    let r = b.reading();
    let (flow, line, bank) = r.pump;
    let [steers, rest] = r.shares;
    let [steering, lift, bucket, leg] = r.rams;
    let [under, stands] = r.holds;
    let [guard, check] = r.valves;
    let mm = |(at, speed): (f64, f64)| format!("{:.0} mm, {:+.0} mm/s", 1e3 * at, 1e3 * speed);
    let (tank, air) = r.tank;
    let (at_breaker, rate, energy) = r.breaker;
    let word = match b.lever(Function::Lift) {
        l if l < -1.0 => "floating",
        l if l < 0.0 => "down",
        l if l > 0.0 => "up",
        _ => "let go",
    };
    let shut = guard < 0.5;
    vec![
        (
            format!(
                "bench 4, a backhoe loader: {:.0} rpm, {:.0} N·m; pump {flow:.0} L/min at {line:.0} bar",
                r.engine.0, r.engine.1
            ),
            Tone::Plain,
        ),
        (
            format!(
                "steering first {steers:.0} L/min, the rest {rest:.0} at {bank:.0} bar; steering rod {}",
                mm(steering)
            ),
            if steers > 5.0 { Tone::Busy } else { Tone::Plain },
        ),
        (
            format!("lift {word}: {}, {under:.0} bar{}", mm(lift), if shut { ", ITS BURST VALVE SHUT" } else { "" }),
            if shut { Tone::Bad } else { Tone::Plain },
        ),
        (
            {
                let (left, share, rail) = r.fuel;
                let (clogged, pump, cold) = r.fuel_faults;
                let mut why = Vec::new();
                if clogged > 0.0 {
                    why.push(format!("filter {:.0} % clogged", 100.0 * clogged));
                }
                if !pump {
                    why.push("LIFT PUMP DEAD".to_owned());
                }
                if cold {
                    why.push("a cold morning".to_owned());
                }
                if left < 1.0 {
                    why.push("TANK DRY".to_owned());
                }
                let note = if why.is_empty() { String::new() } else { format!("; {}", why.join(", ")) };
                format!("fuel: {left:.0} L, {:.0} % of what it asks for, rail {rail:.0} bar{note}", 100.0 * share)
            },
            if r.fuel.1 < 0.5 { Tone::Bad } else { Tone::Plain },
        ),
        fuel_line(&r),
        water_line(&r),
        oil_line(&r),
        wires_line(&r),
        (
            match r.bucket {
                (kg, Some(read)) => format!("bucket: {kg:.0} kg in it, weighed at {read:.0} kg"),
                (kg, None) => format!("bucket: {kg:.0} kg in it, not weighed on this lift"),
            },
            Tone::Plain,
        ),
        (format!("bucket {}; spool {:+.1}", mm(bucket), r.spools[1]), Tone::Plain),
        (
            format!("stabiliser {}, {stands:.0} bar, check {}", mm(leg), if check > 0.5 { "open" } else { "shut" }),
            Tone::Plain,
        ),
        (
            format!(
                "breaker {at_breaker:.0} bar, {rate:.0} blows/s of {energy:.0} J, {:.0} mm in; {:.0} L broken off",
                1e3 * r.slab.0,
                r.slab.1
            ),
            if rate > 0.0 { Tone::Busy } else { Tone::Plain },
        ),
        (
            if r.coupling.0 {
                "breaker's hose coupled on".to_owned()
            } else {
                format!("breaker's hose OFF, its coupling takes {:.0} N to push together", r.coupling.1)
            },
            if r.coupling.0 { Tone::Plain } else { Tone::Busy },
        ),
        (format!("tank {tank:.0} L, {:.1} % air in it", 100.0 * air), if air > 0.02 { Tone::Bad } else { Tone::Plain }),
    ]
}

pub(super) fn tail_lift_lines(t: &TailLift) -> Vec<(String, Tone)> {
    let r = t.reading();
    let (at, speed) = r.platform;
    let (battery, motor, amps) = r.volts;
    let (rpm, hot, tripped) = r.motor;
    let (line, held) = r.oil;
    let (open, silt) = r.valve;
    // The solenoid moves the spool with 40 N to spare.
    let stuck = silt > 40.0;
    vec![
        (
            format!("bench 4, a truck's tail lift, {:.0} kg on it: {at:.2} m up, {:+.0} mm/s", t.load(), 1e3 * speed),
            Tone::Good,
        ),
        (
            format!("battery {battery:.1} V, {:.0} % charged; the motor {motor:.1} V, {amps:.0} A", 100.0 * r.charge),
            if battery < 9.0 || r.charge < 0.05 { Tone::Bad } else { Tone::Plain },
        ),
        (
            format!("motor {rpm:.0} rpm, {hot:.0} °C{}", if tripped { ", ITS THERMAL SWITCH OPEN" } else { "" }),
            if tripped { Tone::Bad } else { Tone::Plain },
        ),
        (format!("pump {line:.0} bar, cylinders {held:.0} bar"), Tone::Plain),
        (
            format!(
                "lowering valve {}, silt holds its spool with {silt:.0} N{}",
                if open { "open" } else { "shut" },
                if stuck { ": STUCK" } else { "" }
            ),
            if stuck { Tone::Bad } else { Tone::Plain },
        ),
        (format!("last came down at {:.0} mm/s", 1e3 * r.landed), Tone::Plain),
    ]
}
