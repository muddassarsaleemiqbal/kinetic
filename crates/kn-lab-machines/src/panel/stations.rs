//! The panel's lines for bench 1's engine on its mounts, benches 3 and 5, and bench 4's split-μ axle and PTO.

use kn_couple_machines::{Loss, PowerBalance};
use kn_shell::text::words;
use kn_storage::pack::Contactors;
use kn_stress::machines::axle::{Axle, Gates, Region};
use kn_stress::machines::cells::{CellLab, Duty, Stage};
use kn_stress::machines::chainsaw::Chainsaw;
use kn_stress::machines::crank::{CRANK_SECONDS, CrankRig, Lid, Load};
use kn_stress::machines::mounted::MountedEngine;
use kn_stress::machines::mower::Mower;
use kn_stress::machines::pto::{PtoReading, PtoRig};
use kn_stress::machines::split::{self, MU, SPUN, SplitAxle};
use kn_stress::machines::starter::{Insulation, MotorStart, Run};
use kn_stress::machines::trouble::{StackReading, Trouble, TroubleReading, TroubledEngine};
use kn_stress::machines::wagon::Pair;
use kn_stress::machines::water::WaterMain;
use kn_stress::machines::workshop::{ShopAirReading, Switch, Workshop};

use crate::palette::Tone;

/// A pack's balance in one line, kW.
fn books(b: &PowerBalance) -> String {
    format!(
        "pack books: in {:.2} kW, out {:.2} kW, cell heat {:.2} kW, stored {:+.2} kW, unaccounted {:.1e} W",
        b.input.value() / 1e3,
        b.output.value() / 1e3,
        (b.loss(Loss::Cell) + b.loss(Loss::Copper) + b.loss(Loss::Side)).value() / 1e3,
        b.stored.value() / 1e3,
        b.unaccounted().value()
    )
}

/// Bench 1's engine on its mounts.
pub(super) fn mounted_lines(m: &MountedEngine) -> Vec<(String, Tone)> {
    let r = m.reading();
    let (word, tone) = if r.cranking {
        ("cranking", Tone::Busy)
    } else if r.running {
        ("running", Tone::Good)
    } else if r.rpm.abs() > 5.0 {
        ("running down", Tone::Busy)
    } else {
        ("stopped", Tone::Plain)
    };
    let state = m.mounts();
    let old = if state.years > 0.0 { format!(", {:.0} years old", state.years) } else { String::new() };
    let torn = if state.torn { ", ONE TORN" } else { "" };
    let stops = if r.snubbed > 0 { format!("; {} stops met", r.snubbed) } else { String::new() };
    vec![
        (
            format!("bench 1, {} on mounts of {:.0} Hz{old}{torn}", m.build().name(), m.heave()),
            if state.torn { Tone::Bad } else { Tone::Plain },
        ),
        (format!("{word}: {:.0} rpm, {:.0} N·m on the dyno", r.rpm, r.load), tone),
        (
            format!(
                "block leans {:.2}° (by torque over stiffness {:.2}°), rocks ±{:.2}°{stops}",
                r.mean_roll.to_degrees(),
                (-r.load / m.roll_stiffness()).to_degrees(),
                r.rock.to_degrees()
            ),
            if r.snubbed > 0 { Tone::Bad } else { Tone::Plain },
        ),
        (format!("pistons shake it by ±{:.0} N; the mounts pass the floor ±{:.0} N", r.shaking, r.passed), Tone::Plain),
    ]
}

/// Bench 1's mower, and how much faster than time it runs.
pub(super) fn mower_lines(m: &Mower, hurry: f64) -> Vec<(String, Tone)> {
    let r = m.reading();
    let bad = |b: bool| if b { Tone::Bad } else { Tone::Plain };
    let turns = r.blade.0 > 5.0;
    let (word, tone) = match (r.harm.1, turns, m.is_lit()) {
        (true, ..) => ("seized", Tone::Bad),
        (false, true, _) => ("cutting", Tone::Good),
        (false, false, true) => ("stalled, let go and pull again", Tone::Bad),
        (false, false, false) => ("stopped", Tone::Plain),
    };
    let [fins, oil, wall] = r.celsius;
    let [flow, leaves, fan] = r.air;
    vec![
        ("bench 1, a mower on an air-cooled engine".to_owned(), Tone::Plain),
        (
            format!(
                "{word}: {:.0} rpm, {:.1} N·m on the blade, {:.0} s at {hurry:.0}x time",
                r.blade.0, r.blade.1, r.time
            ),
            tone,
        ),
        (
            format!("grass {:.0} % of the thickest; throttle {:.0} % open", 100.0 * m.grass(), 100.0 * r.throttle),
            Tone::Plain,
        ),
        (format!("fins {fins:.0} °C, hottest wall {wall:.0} °C"), bad(fins > 190.0)),
        (format!("oil {oil:.0} °C, {:.1} bar", r.oil), bad(turns && r.oil < 0.5)),
        (
            format!(
                "screen {:.0} % matted, shroud {}: {flow:.0} L/s past the fins, out at {leaves:.0} °C, fan {fan:.0} W",
                100.0 * r.matted,
                if m.is_shrouded() { "on" } else { "OFF" }
            ),
            bad(r.matted > 0.5 || !m.is_shrouded()),
        ),
        plug_line(m),
    ]
}

/// The mower's plug, and what its magnet gives it.
fn plug_line(m: &Mower) -> (String, Tone) {
    let r = m.reading();
    let Some(p) = r.plug else { return ("no plug".to_owned(), Tone::Bad) };
    let [needs, has] = p.last;
    let state = match (p.wet > 0.2, p.soot > 0.5e-6) {
        (true, _) => "its lead wet",
        (_, true) => "sooted",
        _ => "clean",
    };
    let line = format!(
        "plug {:.2} mm, {state}: last asked {needs:.1} kV and had {has:.1}; {} sparks missed since the pull",
        p.gap * 1e3,
        r.missed
    );
    (line, if has < needs { Tone::Bad } else { Tone::Plain })
}

/// Bench 1's engine with its circuits, the trouble picked next and how much faster than time it runs.
pub(super) fn troubled_lines(e: &TroubledEngine, next: Trouble, hurry: f64) -> Vec<(String, Tone)> {
    let r = e.reading();
    let (word, tone) = match (r.cranking, r.key, r.rpm > 5.0) {
        _ if r.locked.0 => ("locked, a piston on water", Tone::Bad),
        (true, ..) => ("cranking", Tone::Busy),
        (false, true, true) => ("running", Tone::Good),
        (false, false, true) => ("turning with its key off", Tone::Busy),
        (false, true, false) => ("stalled", Tone::Bad),
        (false, false, false) => ("stopped", Tone::Plain),
    };
    let flap = if e.is_shut() { "; intake flap shut" } else { "" };
    let bad = |b: bool| if b { Tone::Bad } else { Tone::Plain };
    let [water, block, oil] = r.celsius;
    let [gasket, grip, rings] = r.harm;
    let [black, white, blue] = r.smoke;
    let [steam, pool, milky] = r.water;
    let (share, gas, tank) = r.fuel;
    let (vacuum, bowl, injector) = r.tank;
    let ([held, hot, back], (burning, cracked)) = (r.filter, r.burning);
    let (turned, belt) = (r.belt.0, belted(&r));
    let snow =
        if r.grille > 0.0 { format!("; snow in {:.0} % of its grille", 100.0 * r.grille) } else { String::new() };
    let state = match (cracked, burning) {
        (true, _) => "; cracked by its own heat",
        (false, true) => "; to be burnt clean, keep it working",
        (false, false) => "",
    };
    vec![
        (format!("bench 1, engine and its circuits: {}; next {}", e.trouble().name(), next.name()), Tone::Plain),
        (
            format!(
                "{word}: {:.0} rpm, {:.0} N·m on the brake, {:.0} s at {hurry:.0}x time{flap}",
                r.rpm, r.brake, r.time
            ),
            tone,
        ),
        (
            format!(
                "coolant {water:.0} °C at the gauge, {:.1} L, {:.2} bar; block {block:.0} °C{snow}",
                r.coolant.0, r.coolant.1
            ),
            bad(block > 115.0 || r.coolant.0 < 14.0 || r.grille > 0.8),
        ),
        (
            format!("oil {oil:.0} °C, {:.1} bar, {:.1} L in the sump; {belt}", r.oil.0, r.oil.1),
            bad((r.oil.0 < 0.5 && r.rpm > 300.0) || turned < 0.98),
        ),
        (
            format!(
                "fuel {:.0} % of what it asks, {:.0} % gas in the filter, {tank:.1} L in the tank",
                100.0 * share,
                100.0 * gas
            ),
            bad(share < 0.9 && r.key),
        ),
        (
            format!(
                "tank {vacuum:.2} bar under the air; water light {}; injectors give {:.0} %",
                if bowl > 0.5 { "ON" } else { "off" },
                100.0 * injector
            ),
            bad(vacuum > 0.05 || bowl > 0.5 || injector < 0.95),
        ),
        (
            format!(
                "boost {:.2} bar; smoke {black:.2} black, {white:.2} white, {blue:.2} blue, {steam:.1} steam g/s",
                r.boost
            ),
            Tone::Plain,
        ),
        stacked(&r.stack),
        reddened(&r.stack),
        (
            format!(
                "water on a piston {pool:.0} cm³, in the oil {:.1} %; rod bent {:.1} mm",
                100.0 * milky,
                r.locked.1
            ),
            bad(pool > 1.0 || milky > 0.01 || r.locked.1 > 0.0),
        ),
        (
            format!(
                "gasket open {gasket:.2} mm², pistons grip {:.0} %, rings {rings:.1} times a new gap",
                100.0 * grip
            ),
            bad(gasket > 0.0 || grip > 0.0 || rings > 2.0),
        ),
        (
            format!("soot filter {held:.1} g/L at {hot:.0} °C, exhaust backed up {back:.2} bar{state}"),
            bad(cracked || held > 10.0),
        ),
        returned(&r),
        dosed(&r),
    ]
}

/// Its fan's belt.
fn belted(r: &TroubleReading) -> String {
    let (turned, worn, warmer) = r.belt;
    match (worn < 1.0, turned < 0.98) {
        (false, _) => "BELT GONE".to_owned(),
        (true, true) => format!(
            "belt squealing, turns the fan at {:.0} %, {warmer:.0} K hot, worn {:.0} %",
            100.0 * turned,
            100.0 * worn
        ),
        (true, false) => "belt sound".to_owned(),
    }
}

/// The exhaust let back into its intake, what leaks out of its manifold and what dust has done to its turbocharger.
fn returned(r: &TroubleReading) -> (String, Tone) {
    let [share, open, cooler] = r.egr;
    let leaks = if r.leaks > 0.0 { format!("; its manifold leaks {:.0} g/s", r.leaks) } else { String::new() };
    let blades = if r.blades > 0.01 {
        format!("; its compressor's blades {:.0} % eaten", 100.0 * r.blades)
    } else {
        String::new()
    };
    let line = format!(
        "{:.0} % of its charge is exhaust, the valve {:.0} % open, its cooler at {:.0} %{leaks}{blades}",
        100.0 * share,
        100.0 * open,
        100.0 * cooler
    );
    (line, if r.leaks > 0.0 || r.blades > 0.1 { Tone::Bad } else { Tone::Plain })
}

/// Its NOx, and the DEF that takes it out.
fn dosed(r: &TroubleReading) -> (String, Tone) {
    let ([made, left], [full, thawed, allowed]) = (r.nox, r.def);
    let ice = if thawed < 1.0 { format!(", {:.0} % of it thawed", 100.0 * thawed) } else { String::new() };
    let held =
        if allowed < 1.0 { format!("; it is HELD to {:.0} % for want of it", 100.0 * allowed) } else { String::new() };
    let line =
        format!("NOx {made:.0} mg/s, {left:.0} out of the stack; DEF tank {:.0} % full{ice}{held}", 100.0 * full);
    (line, if allowed < 1.0 { Tone::Bad } else { Tone::Plain })
}

/// What leaves bench 1's stack.
fn stacked(s: &StackReading) -> (String, Tone) {
    let steam = s.steam.map_or_else(String::new, |[from, to]| format!(", steam from {from:.1} to {to:.0} m"));
    let (speed, celsius) = s.gas;
    let line = format!(
        "stack: {speed:.0} m/s at {celsius:.0} °C, {:.0} % dark, rain cap {:.0}° open{steam}",
        100.0 * s.dark,
        s.cap
    );
    (line, Tone::Plain)
}

/// What the exhaust heats and blackens.
fn reddened(s: &StackReading) -> (String, Tone) {
    let (celsius, glows) = s.manifold;
    let red = if glows { ", red in the dark" } else { "" };
    let line = format!("manifold {celsius:.0} °C{red}; the panel past the stack {:.0} % black", 100.0 * s.blackened);
    (line, if glows { Tone::Busy } else { Tone::Plain })
}

/// Bench 3's motor start.
pub(super) fn motor_lines(m: &MotorStart) -> Vec<(String, Tone)> {
    let r = m.reading();
    let (word, tone) = match r.run {
        Run::Stopped => ("stopped", Tone::Plain),
        Run::Starting => ("starting", Tone::Busy),
        Run::Running => ("running", Tone::Good),
        Run::Tripped => ("tripped", Tone::Bad),
        Run::Burnt => ("burnt out", Tone::Bad),
    };
    let (warmth, heat) = match r.insulation {
        Insulation::Normal => ("within its rated rise", Tone::Good),
        Insulation::Warning => ("past its rated rise", Tone::Busy),
        Insulation::Alarm => ("past its insulation's class", Tone::Bad),
        Insulation::Failed => ("its winding shorted to its frame", Tone::Bad),
    };
    let up = r.started.map_or_else(String::new, |t| format!(", up in {t:.2} s"));
    let devices =
        r.devices.map_or_else(String::new, |(d, s)| format!("; its starter's devices {d:.0} °C on a sink at {s:.0}"));
    let earth = r.earth.map(|e| {
        let (volts, calls) = e.star;
        (
            format!(
                "supply {}, its star point at {volts:.0} V{}; {}",
                if e.earthed { "earthed" } else { "UNEARTHED" },
                if calls { ", ITS MONITOR CALLS OUT" } else { "" },
                match e.touching {
                    0 => "no phase touches the frame".to_owned(),
                    n => format!("{n} OF ITS PHASES ON THE FRAME"),
                }
            ),
            if calls || e.touching > 0 { Tone::Bad } else { Tone::Plain },
        )
    });
    let mut out = vec![
        (
            format!(
                "bench 3, {} of 15 kW on its fan, {}: {word} at {:.1} s{up}",
                m.model().name(),
                m.method().name(),
                r.time
            ),
            tone,
        ),
        (
            format!(
                "{:.0} rpm, slip {:.4}, {:.0} N·m; {:.1} A (peak {:.1} A)",
                r.rpm, r.slip, r.torque, r.amps, r.peak
            ),
            Tone::Plain,
        ),
        (
            format!(
                "motor at {:.1} Hz; {:.1} kW and {:.1} A off the line; overload at {:.0} % of its trip{}{}",
                r.hertz,
                1e-3 * r.line,
                r.line_amps,
                100.0 * r.relay,
                if r.limiting { ", HELD to its current limit" } else { "" },
                if r.single_phased { ", single-phased" } else { "" }
            ),
            if r.single_phased { Tone::Bad } else { Tone::Plain },
        ),
        (
            format!(
                "winding {:.0} °C, frame {:.0} °C: {warmth}{devices}{}",
                r.winding,
                r.frame,
                if r.jammed { "; its shaft is jammed" } else { "" }
            ),
            heat,
        ),
    ];
    out.extend(earth);
    out
}

/// Bench 3's workshop motor.
pub(super) fn workshop_lines(w: &Workshop) -> Vec<(String, Tone)> {
    let r = w.reading();
    let (word, tone) = match (r.on, r.cut, r.insulation) {
        (_, _, Insulation::Failed) => ("burnt out", Tone::Bad),
        (_, true, _) => ("cut out by its protector", Tone::Bad),
        (false, ..) => ("switched off", Tone::Plain),
        _ if r.rpm.abs() < 1.0 => ("humming", Tone::Bad),
        _ if r.starting => ("starting", Tone::Busy),
        _ => ("running", Tone::Good),
    };
    let switch = match r.switch {
        Switch::Works => "its switch works",
        Switch::Welded => "its switch is welded shut",
        Switch::Open => "its switch is stuck open",
    };
    let [main, starting] = r.windings;
    let faulty = !r.capacitor || r.switch != Switch::Works || r.jammed || !r.protected;
    vec![
        (format!("bench 3, 1.5 kW workshop motor off a 230 V socket: {word}"), tone),
        (format!("{:.0} rpm, {:.1} N·m; {:.1} A, {:.0} W", r.rpm, r.torque, r.amps, r.power), Tone::Plain),
        (format!("main winding {main:.1} A, starting winding {starting:.1} A"), Tone::Plain),
        (
            format!(
                "capacitor {}{}, {switch}{}{}",
                if r.capacitor { "good" } else { "dried out" },
                if r.run { ", and one to run on" } else { "" },
                if r.jammed { ", shaft jammed" } else { "" },
                if r.protected { "" } else { ", no protector" }
            ),
            if faulty { Tone::Bad } else { Tone::Plain },
        ),
        (
            format!("winding {:.0} °C", r.winding),
            if r.insulation == Insulation::Normal { Tone::Plain } else { Tone::Bad },
        ),
        drum_line(r.paid, r.drum),
        shop_air(&r.air),
        shop_pump(&r.air),
    ]
}

/// The tank of the compressor it turns.
fn shop_air(a: &ShopAirReading) -> (String, Tone) {
    let switch = if a.calls { "calls for air" } else { "is content" };
    let tap = if a.tap { format!("its tap draws {:.0} L/min", a.free[1]) } else { "its tap is shut".to_owned() };
    (format!("24 L tank {:.1} bar, its switch {switch} (6 to 8); {tap}", a.bar[0]), Tone::Plain)
}

/// The compressor's pump.
fn shop_pump(a: &ShopAirReading) -> (String, Tone) {
    let coked = if a.carbon > 0.5 { "; its valves are coked" } else { "" };
    let stuck = if a.stuck { "; its unloading valve is stuck" } else { "" };
    let line = format!(
        "its pump gives {:.0} L/min at {:.0} °C against {:.1} bar, its head {:.0} °C{coked}{stuck}",
        a.free[0], a.hot[1], a.bar[1], a.hot[0]
    );
    (line, if a.carbon > 0.5 || a.stuck { Tone::Bad } else { Tone::Plain })
}

/// What the extension drum the workshop motor is fed through is doing, if it is fed through one.
fn drum_line(paid: Option<f64>, (hottest, drop, cut): (f64, f64, bool)) -> (String, Tone) {
    let Some(out) = paid else {
        return ("plugged straight into the socket".to_owned(), Tone::Plain);
    };
    let how = if out < 1.0 { "left wound".to_owned() } else { format!("{out:.0} m of 50 paid out") };
    let tone = if cut {
        Tone::Bad
    } else if hottest > 70.0 {
        Tone::Busy
    } else {
        Tone::Plain
    };
    (
        format!(
            "through its extension drum, {how}: {hottest:.0} °C in the drum, {drop:.1} V lost{}",
            if cut { ", its cut-out open" } else { "" }
        ),
        tone,
    )
}

/// Bench 3's chainsaw.
pub(super) fn saw_lines(saw: &Chainsaw) -> Vec<(String, Tone)> {
    let r = saw.reading();
    let (word, tone) = if r.braked {
        ("its chain brake is on", Tone::Bad)
    } else if r.kick.0 > 1.0 {
        ("thrown up by its nose", Tone::Bad)
    } else if r.cutting {
        ("cutting", Tone::Busy)
    } else if r.chain > 1.0 {
        ("running, out of the wood", Tone::Good)
    } else {
        ("idling, its chain still", Tone::Plain)
    };
    let (depth, across, bite) = r.cut;
    let seal = if r.seized {
        ("its piston has SEIZED".to_owned(), Tone::Bad)
    } else if r.seal.0 {
        (format!("its crank seal passes air, so it runs lean; the piston is at {:.0} °C", r.piston), Tone::Bad)
    } else {
        (format!("its crank seal holds, the piston at {:.0} °C", r.piston), Tone::Plain)
    };
    vec![
        (format!("bench 3, a 50 cm³ chainsaw on a {:.0} mm log: {word}", 1e3 * across), tone),
        (format!("{:.0} rev/min, {:.2} N·m; its chain at {:.1} m/s", r.engine.0, r.engine.1, r.chain), Tone::Plain),
        (
            format!(
                "its clutch {} at {:.1} N·m, its lining {:.0} °C",
                if r.clutch.0 { "slipping" } else { "holding" },
                r.clutch.1,
                r.clutch.2
            ),
            if r.clutch.2 > 250.0 { Tone::Bad } else { Tone::Plain },
        ),
        (
            format!("{:.0} mm of {:.0} cut, {:.3} mm a cutter, {:.0} mm/s in", 1e3 * depth, 1e3 * across, bite, r.feed),
            if r.through { Tone::Good } else { Tone::Plain },
        ),
        (
            format!("the bar is {:.0} degrees up, going {:.0} a second", r.kick.0, r.kick.1),
            if r.kick.0 > 20.0 { Tone::Bad } else { Tone::Plain },
        ),
        seal,
    ]
}

/// Bench 3's water main.
pub(super) fn main_lines(main: &WaterMain) -> Vec<(String, Tone)> {
    let r = main.reading();
    let (word, tone) = if r.line.burst {
        ("BURST", Tone::Bad)
    } else if r.line.parted {
        ("the column has parted", Tone::Bad)
    } else if r.line.open > 0.99 {
        ("running, its valve open", Tone::Plain)
    } else if r.line.open > 0.0 {
        ("its valve shutting", Tone::Busy)
    } else {
        ("its valve shut", Tone::Good)
    };
    let shut = match r.shut {
        None => "its valve has not been touched".to_owned(),
        Some(over) if over <= 0.0 => "it was slammed shut".to_owned(),
        Some(over) => format!("it was eased shut over {over:.0} s"),
    };
    vec![
        (format!("bench 3, a 100 mm water main, 200 m from the tank: {word}"), tone),
        (
            format!(
                "{:.2} m/s, {:.1} bar at the valve; it ran at {:.1}",
                r.line.speed,
                1e-5 * r.line.pressure,
                1e-5 * r.running
            ),
            Tone::Plain,
        ),
        (
            format!(
                "it has stood {:.1} bar at most and {:.1} at least, of {:.0} it is rated for",
                1e-5 * r.line.highest,
                1e-5 * r.line.lowest,
                1e-5 * r.rating
            ),
            if r.line.burst { Tone::Bad } else { Tone::Plain },
        ),
        (shut, Tone::Plain),
        (
            if r.vessel {
                format!("an air vessel on the line, its gas down to {:.0} L", 1e3 * r.line.vessel)
            } else {
                "no air vessel on the line".to_owned()
            },
            if r.vessel { Tone::Good } else { Tone::Plain },
        ),
    ]
}

/// Bench 3's e-axle.
pub(super) fn axle_lines(a: &Axle) -> Vec<(String, Tone)> {
    let r = a.reading();
    let tone = match r.region {
        Region::Idle => Tone::Plain,
        Region::Mtpa => Tone::Good,
        Region::FieldWeakening | Region::Mtpv => Tone::Busy,
        Region::Tripped | Region::Rectifying | Region::Shorted => Tone::Bad,
    };
    vec![
        (format!("bench 3, e-axle off the EV pack: {}, asked for {:+.0} N·m", r.region.name(), r.demand), tone),
        (
            format!(
                "{:.0} rpm, {:.1} km/h, {:.0} N·m; i_d {:.0} A, i_q {:.0} A",
                r.rpm, r.kmh, r.torque, r.current.id, r.current.iq
            ),
            Tone::Plain,
        ),
        (
            format!(
                "link {:.1} V, {:.1} kW; pack {:.0} A, charge {:.1}–{:.1} %{}",
                r.link,
                r.dc_power / 1e3,
                r.amps,
                100.0 * r.charge.0,
                100.0 * r.charge.1,
                if r.connected { "" } else { ", disconnected" }
            ),
            if r.connected { Tone::Plain } else { Tone::Bad },
        ),
        (books(&a.balance()), Tone::Plain),
        (
            format!(
                "inverter {}; {}",
                match r.gates {
                    Gates::Driven => "on",
                    Gates::Off => "off",
                    Gates::Shorted => "shorting the machine",
                },
                r.tow.map_or_else(|| "not towed".into(), |f| format!("tow rope pulling {:.2} kN", f / 1e3)),
            ),
            if r.gates == Gates::Driven { Tone::Plain } else { Tone::Busy },
        ),
        contactor_line(a),
        fuse_line(a),
        (
            format!(
                "coolant {:.0} °C, winding {:.0} °C, magnets {:.0} °C with {:.0} % of their strength",
                a.coolant(),
                r.winding,
                r.magnets,
                100.0 * r.strength
            ),
            if r.strength < 1.0 { Tone::Bad } else { Tone::Plain },
        ),
        (
            format!(
                "inverter's devices {:.0} °C{}, allowed {:.0} % of its current",
                r.devices.0,
                if a.pumped() { "" } else { ", its coolant pump STOPPED" },
                100.0 * r.devices.1
            ),
            if r.devices.1 < 1.0 { Tone::Bad } else { Tone::Plain },
        ),
    ]
}

/// Its main fuse, and the cable it guards.
fn fuse_line(a: &Axle) -> (String, Tone) {
    let Some(f) = a.pack().fuse() else { return ("no main fuse".into(), Tone::Bad) };
    let state = if f.arcing().0 {
        format!("MELTED AND BURNING ON, {:.0} kJ so far", f.arcing().1.value() / 1e3)
    } else if f.is_blown() {
        "blown".into()
    } else {
        format!("{:.0} % of the way to melting", 100.0 * f.heated())
    };
    let cable = if a.crushed() { "crushed: a dead short" } else { "sound" };
    (format!("main fuse {state}; cable {cable}"), if f.is_blown() || a.crushed() { Tone::Bad } else { Tone::Plain })
}

/// The e-axle's pack's contactors and insulation.
fn contactor_line(a: &Axle) -> (String, Tone) {
    let Some(b) = a.pack().bms() else { return ("no battery management".into(), Tone::Plain) };
    let welded = match b.welded() {
        [false, false] => "sound",
        [true, true] => "both welded shut",
        _ => "one welded shut",
    };
    let (wet, through) = a.leak();
    let bad = b.fault().is_some() || b.welded() != [false; 2];
    let line = format!(
        "contactors {}{}, {welded}, inrush {:.0} A; pack {}, a hand on it takes {:.1} mA{}",
        words(b.contactors()),
        b.fault().map_or_else(String::new, |f| format!(" on a fault ({})", words(f))),
        b.inrush().value(),
        if wet { "wet" } else { "dry" },
        through.value() * 1e3,
        if a.unplugged() { "; its plug is out" } else { "" }
    );
    (line, if bad { Tone::Bad } else { Tone::Plain })
}

/// Bench 5's cell lab.
pub(super) fn cell_lines(c: &CellLab, warp: f64) -> Vec<(String, Tone)> {
    let (r, s) = (c.reading(), c.setup());
    let mut faults = Vec::new();
    for (on, word) in [(s.weak, "weak cell"), (s.nailed, "nailed cell"), (s.barrier, "barriers")] {
        if on {
            faults.push(word);
        }
    }
    faults.push(if s.pump { "pump running" } else { "pump stopped" });
    let (contactors, fault) = c.bms();
    let fast = c.fast().filter(|_| c.duty() == Duty::Fast).map(|f| {
        let (volts, amps) = f.gives();
        let told = match f.stage() {
            Stage::Tries(_) => "trying the insulation".to_owned(),
            Stage::Failed(why) => format!("stopped: {}", words(why)),
            Stage::Charges => format!("{:.0} kW from the mains", f.draws().value() / 1e3),
            other => words(other),
        };
        let pin = f.hottest_pin().to_celsius();
        (format!("fast charger {:.0} V, {:.0} A, pins {pin:.0} °C; {told}", volts.value(), amps.value()), Tone::Busy)
    });
    let bms = match (contactors, fault) {
        (_, Some(f)) => (format!("BMS open: {}", words(f)), Tone::Bad),
        (Contactors::Closed, None) => ("BMS closed".to_owned(), Tone::Good),
        (k, None) => (format!("BMS {}", words(k)), Tone::Busy),
    };
    [
        (
            format!("bench 5, cell lab: {}, {}; ×{warp:.0}, {:.0} s", c.duty().name(), faults.join(", "), r.time),
            Tone::Plain,
        ),
        (
            format!(
                "pack {:.1} V, {:+.1} A, {:+.2} Ah given; cells {:.3}–{:.3} V, {:.1}–{:.1} %",
                r.volts,
                r.amps,
                r.amp_hours,
                r.cells.0,
                r.cells.1,
                100.0 * r.charge.0,
                100.0 * r.charge.1
            ),
            Tone::Plain,
        ),
        (
            format!(
                "hottest {:.1} °C (cell {}), {} run away, {} bleeding; {}",
                r.hottest.0,
                r.hottest.1 + 1,
                r.runaway,
                r.bleeding,
                bms.0
            ),
            if r.runaway > 0 { Tone::Bad } else { bms.1 },
        ),
        (books(&c.balance()), Tone::Plain),
    ]
    .into_iter()
    .chain(fast)
    .collect()
}

/// Bench 5's crank rig.
pub(super) fn crank_lines(c: &CrankRig, warp: f64) -> Vec<(String, Tone)> {
    let r = c.reading();
    let load = match c.load() {
        Load::Rest => "resting".to_owned(),
        Load::Crank => format!("cranking, {CRANK_SECONDS:.0} s at 760 A"),
        Load::Draw(a) => format!("drawing {a:.1} A"),
        Load::Charge(v) => format!("on a {v:.1} V charger"),
    };
    let (charge, frozen) = c.state();
    let ill = c.condition();
    let mut out = vec![
        (format!("bench 5, crank rig in a {:.0} °C bath: {load}; ×{warp:.0}", c.celsius()), Tone::Plain),
        (
            format!("{:.3} V, {:.1} A at {:.0} s; {:.2} Ah delivered", r.volts, r.amps, r.time, r.delivered),
            if r.amps > 0.0 { Tone::Busy } else { Tone::Plain },
        ),
        (
            format!(
                "charge {:.0} %, water {:.0} %, plates sulphated {:.0} %{}{}",
                100.0 * charge,
                100.0 * ill.water,
                100.0 * ill.sulphate,
                if frozen { ", frozen" } else { "" },
                if ill.cracked { ", case cracked" } else { "" }
            ),
            if ill.cracked || ill.active() < 0.9 { Tone::Bad } else { Tone::Plain },
        ),
    ];
    out.push(housing_line(c));
    if let Some(v) = r.at_thirty {
        out.push((format!("30 s: {v:.3} V (SAE J537 asks 7.2 V)"), if v >= 7.2 { Tone::Good } else { Tone::Bad }));
    }
    if let Load::Draw(a) = c.load() {
        let want = c.peukert(a) / 3600.0;
        let line = r.spent.map_or_else(
            || format!("Peukert's time at 1.25: {want:.3} h"),
            |t| format!("spent at {:.3} h; Peukert's time at 1.25: {want:.3} h", t / 3600.0),
        );
        out.push((line, if r.spent.is_some() { Tone::Good } else { Tone::Plain }));
    }
    out
}

/// The box the crank rig's battery stands in and the hydrogen in it.
fn housing_line(c: &CrankRig) -> (String, Tone) {
    let h = c.housing();
    if let Some(b) = h.blast() {
        let how = if b.burst { "burst" } else { "held" };
        let (bar, kj) = (b.pressure.value() / 1e5, b.energy.value() / 1e3);
        return (format!("the box went off and {how}: {bar:.2} bar, {kj:.1} kJ let go"), Tone::Bad);
    }
    let (share, lights) = h.hydrogen();
    let gives = format!("{:.2} L/h of hydrogen", h.gassing());
    match h.lid() {
        Lid::Off => (format!("in the open: {gives}"), Tone::Plain),
        lid => {
            let how = if lid == Lid::Shut { "a taped box" } else { "a vented box" };
            let tone = if lights { Tone::Bad } else { Tone::Plain };
            (format!("in {how}: {gives}, {:.1} % in its air (lights at 4 %)", 100.0 * share), tone)
        }
    }
}

/// Bench 5's tank wagons.
pub(super) fn wagon_lines(p: &Pair) -> Vec<(String, Tone)> {
    let mut out = vec![(
        format!("bench 5, two tank wagons half full braked at {:.2} m/s²: {:.1} s", p.braking(), p.time()),
        Tone::Plain,
    )];
    for (w, (name, peak)) in p.wagons().iter().zip(["bare", "3 baffles"].into_iter().zip(p.peaks())) {
        out.push((
            format!(
                "{name}: {:.2} m/s, {:.1} m; the slosh pushes {:+.1} kN (peak {:.1} kN)",
                w.speed(),
                w.distance(),
                w.push() / 1e3,
                peak / 1e3
            ),
            if w.speed() > 0.0 { Tone::Busy } else { Tone::Good },
        ));
    }
    out
}

/// Bench 4's split-μ axle: the carrier's torque rises until a wheel spins, falls, rests and rises again.
pub(super) fn split_lines(a: &SplitAxle, diff: usize) -> Vec<(String, Tone)> {
    let r = a.reading();
    let name = split::STATIONS.get(diff).copied().unwrap_or("?");
    let spun = r.spins.iter().any(|w| w.abs() > SPUN);
    let ([left, right], [high, low], [grip_l, grip_r], [spin_l, spin_r]) = (r.wheels, MU, r.traction, r.spins);
    vec![
        (
            format!("bench 4, a stalled axle on split μ ({high:.1} left, {low:.1} right): {name} differential"),
            Tone::Plain,
        ),
        (
            format!("carrier {:.0} N·m driven ({:.0} at the differential), {:.1} s", r.applied, r.carrier, r.time),
            if spun { Tone::Bad } else { Tone::Busy },
        ),
        (
            format!(
                "half-shafts {left:.0} and {right:.0} N·m; grip {grip_l:.0} and {grip_r:.0} N; wheels {spin_l:.2} and \
                 {spin_r:.2} rad/s"
            ),
            if spun { Tone::Bad } else { Tone::Plain },
        ),
    ]
}

/// Bench 4's PTO and baler.
pub(super) fn pto_lines(p: &PtoRig) -> Vec<(String, Tone)> {
    let r = p.reading();
    let (state, tone) = match (r.engaged, r.locked) {
        (false, _) => ("braked", Tone::Plain),
        (true, false) => ("soft-starting", Tone::Busy),
        (true, true) => ("engaged", Tone::Good),
    };
    vec![
        (format!("bench 4, 540 PTO into a 40 kg·m² baler: {state} at {:.1} s", r.time), tone),
        (
            format!(
                "engine {:.0} rpm, {:.0} N·m; stub {:.0} rpm; rotor {:.0} rpm{}",
                r.engine_rpm,
                r.engine_torque,
                r.stub_rpm,
                r.rotor_rpm,
                if r.driving { "" } else { ", overrunning" }
            ),
            Tone::Plain,
        ),
        limiter_line(&r),
    ]
}

/// What saves the baler's drive, and how it stands.
fn limiter_line(r: &PtoReading) -> (String, Tone) {
    let jammed = if r.jammed { "; rotor jammed" } else { "" };
    let shaft = match r.shaft {
        Some((_, true)) => "; the PTO shaft TWISTED OFF".to_owned(),
        Some((peak, false)) => format!("; the PTO shaft has carried {peak:.0} of 2,400 N·m"),
        None => String::new(),
    };
    let off = r.sheared || r.shaft.is_some_and(|s| s.1);
    if let Some((slipping, celsius, holds, seized)) = r.slip {
        let state = match (seized, slipping && r.engaged && r.locked) {
            (true, _) => "RUSTED together",
            (false, true) => "slipping",
            (false, false) => "holding",
        };
        let tone = if off || celsius > 250.0 {
            Tone::Bad
        } else if seized || slipping {
            Tone::Busy
        } else {
            Tone::Plain
        };
        return (format!("slip clutch {state}: {celsius:.0} °C, good for {holds:.0} N·m{shaft}{jammed}"), tone);
    }
    if let Some(out) = r.cut_out {
        let state = if out { "CUT OUT until the shaft is slowed" } else { "driving" };
        let tone = if off {
            Tone::Bad
        } else if out {
            Tone::Busy
        } else {
            Tone::Plain
        };
        return (format!("cam clutch {state}{shaft}{jammed}"), tone);
    }
    let sheared = if r.sheared { ", sheared" } else { "" };
    let tone = if off { Tone::Bad } else { Tone::Plain };
    (format!("shear bolt peak {:.0} of 1,500 N·m{sheared}{jammed}", r.bolt_peak), tone)
}
