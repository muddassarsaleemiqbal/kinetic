//! The panel's lines for what is electric: bench 3's motors and its e-axle, and bench 5's cells and its battery.

use kn_couple_machines::{Loss, PowerBalance};
use kn_shell::text::words;
use kn_storage::pack::Contactors;
use kn_stress::machines::axle::{Axle, Gates, Region};
use kn_stress::machines::cells::{CellLab, Duty, Stage};
use kn_stress::machines::crank::{CRANK_SECONDS, CrankRig, Lid, Load};
use kn_stress::machines::starter::{Insulation, MotorStart, Run};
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
