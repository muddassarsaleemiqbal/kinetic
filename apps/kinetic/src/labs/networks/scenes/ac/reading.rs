//! What hovering over each part of the three-phase bench reads.

use kn_net::ac::{Breaker, FaultKind};
use kn_physics::World;

use super::{Ac, SPEED, probe, rpm, trip_words};

/// Names of the drive's cables, in build order.
const DC_NAMES: [&str; 4] = ["Bank + to drive", "Drive to bank -", "Contactor to motor +", "Motor - to drive"];

pub(super) fn read(ac: &Ac, world: &World, p: u16) -> String {
    match p {
        probe::BANK => bank(ac),
        probe::DRIVE => drive(ac, world),
        probe::MOTOR => motor(ac, world),
        probe::SHAFT | probe::TACHO => shaft(ac, world),
        probe::GENERATOR | probe::FREQUENCY => generator(ac, world),
        probe::BREAKER => breaker(ac),
        probe::TRANSFORMER => transformer(ac),
        probe::DISTRIBUTION | probe::VOLTMETER | probe::AMMETER => distribution(ac),
        probe::FAULT => fault(ac),
        probe::HEATERS | probe::HEATER_CABLE => load(ac, ac.heaters, "Heater bank: 3 x 8 kW resistive (N)"),
        p if (probe::BANK1..probe::BANK1 + 3).contains(&p) || (probe::DROP1..probe::DROP1 + 3).contains(&p) => {
            let k = usize::from(if p >= probe::DROP1 { p - probe::DROP1 } else { p - probe::BANK1 });
            lamp_bank(ac, k)
        }
        probe::GEN_LINE => line(ac, 0, "Generator to breaker: 3 x 16 mm2, 3 m"),
        probe::HV_LINE => line(ac, 1, "Breaker to transformer: 3 x 16 mm2, 3 m"),
        probe::LV_LINE => line(ac, 2, "Transformer to distribution: 4 x 10 mm2, 15 m"),
        p => {
            let n = usize::from(p.saturating_sub(probe::CABLES));
            match (ac.dc_cables.get(n), DC_NAMES.get(n)) {
                (Some(c), Some(name)) => c.read(&ac.dc, name),
                _ => String::new(),
            }
        }
    }
}

fn bank(ac: &Ac) -> String {
    ac.dc.get(ac.battery).map_or_else(String::new, |b| {
        format!(
            "DC bank: 480 V lead-acid (240 cells), 100 Ah, 0.24 Ω\nEMF {:.1} V, terminals {:.1} V\n{:.1} A out, {:.2} kW\ncharge {:.1} %",
            b.emf().value(),
            b.terminal_voltage().value(),
            b.current().value(),
            b.power().value() / 1e3,
            b.state_of_charge() * 100.0
        )
    })
}

fn drive(ac: &Ac, world: &World) -> String {
    let duty = ac.dc.get(ac.chopper).map_or(0.0, |c| c.duty());
    let out = ac.dc.get(ac.chopper).map_or(0.0, |c| c.output_current().value());
    let closed = ac.dc.get(ac.contactor).is_some_and(|c| c.closed);
    format!(
        "Drive: chopper and speed governor (G)\ngovernor {}, contactor {}\nset 1500 rpm, shaft {:.1} rpm\nduty {:.3}, output {:.1} A (limit 150 A)",
        if ac.governor.on { "ON" } else { "off" },
        if closed { "closed" } else { "open" },
        rpm(ac.speed(world)),
        duty,
        out
    )
}

fn motor(ac: &Ac, world: &World) -> String {
    ac.dc.get(ac.motor).map_or_else(String::new, |m| {
        format!(
            "Drive motor: DC, k = 1.9 V·s/rad, 0.4 Ω\n{:.1} A, back-EMF {:.1} V\n{:.1} N·m on the shaft, {:.0} rpm",
            m.current().value(),
            m.back_emf().value(),
            m.torque().value(),
            rpm(ac.speed(world))
        )
    })
}

fn shaft(ac: &Ac, world: &World) -> String {
    let w = ac.speed(world);
    let motor = ac.dc.get(ac.motor).map_or(0.0, |m| m.torque().value());
    let taken = ac.net.get(ac.generator).map_or(0.0, |g| g.torque().value());
    format!(
        "Shaft and coupling: motor to generator\n{:.1} rpm ({w:.2} rad/s, set {SPEED:.2})\nmotor drives {motor:.1} N·m, generator takes {:.1} N·m",
        rpm(w),
        -taken
    )
}

fn generator(ac: &Ac, world: &World) -> String {
    let Some(g) = ac.net.get(ac.generator) else { return String::new() };
    let i = g.currents();
    let hz = ac.net.frequency().value() / core::f64::consts::TAU;
    format!(
        "Generator: 30 kVA, 400 V, 4 poles, x\"d 0.12\nEMF {:.1} V a phase at {:.0} rpm, {hz:.2} Hz\ncurrents {:.1} / {:.1} / {:.1} A\n{:.2} kW, {:.1} N·m on its shaft",
        g.emf().value(),
        rpm(ac.speed(world)),
        i[0].value(),
        i[1].value(),
        i[2].value(),
        g.power().value() / 1e3,
        -g.torque().value()
    )
}

fn breaker(ac: &Ac) -> String {
    let Some(b) = ac.net.get(ac.breaker) else { return String::new() };
    let i = b.currents();
    let state = if b.closed() { "closed".to_string() } else { trip_words(b.trip()) };
    let mut s = format!(
        "Breaker: 25 A moulded case, magnetic C (187.5 A)\n{state}\ncurrents {:.1} / {:.1} / {:.1} A\nthermal element {:.0} % of its trip",
        i[0].value(),
        i[1].value(),
        i[2].value(),
        100.0 * b.heat() / b.law().limit()
    );
    if let Some((m, t)) = ac.run.onset {
        s.push_str(&format!("\noverload began at {m:.2} x: its curve opens it in {t:.1} s"));
    }
    if !b.closed() {
        s.push_str("\nB closes it");
    }
    s
}

fn transformer(ac: &Ac) -> String {
    let lv: Vec<f64> = (0..3).map(|k| ac.phase_voltage(k).abs()).collect();
    let currents = ac.lines.get(2).and_then(|h| ac.net.get(*h)).map(|l| l.currents());
    let i = currents.map_or([0.0; 4], |c| c.map(|a| a.value()));
    format!(
        "Transformer: 30 kVA Dyn11 400/400 V, uk 4 %\nstar point earthed\nLV currents {:.1} / {:.1} / {:.1} A, N {:.1} A\nat the box {:.1} / {:.1} / {:.1} V",
        i[0],
        i[1],
        i[2],
        i[3],
        lv.first().unwrap_or(&0.0),
        lv.get(1).unwrap_or(&0.0),
        lv.get(2).unwrap_or(&0.0)
    )
}

fn distribution(ac: &Ac) -> String {
    let v: Vec<f64> = (0..3).map(|k| ac.phase_voltage(k).abs()).collect();
    let i = ac.lines.get(2).and_then(|h| ac.net.get(*h)).map_or([0.0; 4], |l| l.currents().map(|a| a.value()));
    format!(
        "Distribution box\nL-N {:.1} / {:.1} / {:.1} V\nL1 {:.1} A  L2 {:.1} A  L3 {:.1} A  N {:.2} A",
        v.first().unwrap_or(&0.0),
        v.get(1).unwrap_or(&0.0),
        v.get(2).unwrap_or(&0.0),
        i[0],
        i[1],
        i[2],
        i[3]
    )
}

fn fault(ac: &Ac) -> String {
    let Some(f) = ac.net.get(ac.fault) else { return String::new() };
    let i = f.currents();
    let kind = match f.kind {
        FaultKind::None => "none (T three-phase, Y line to earth)",
        FaultKind::ThreePhase => "BOLTED THREE-PHASE",
        FaultKind::LineToEarth => "BOLTED L1 TO EARTH",
    };
    let open = ac.net.get(ac.breaker).is_some_and(|b: &Breaker| !b.closed());
    format!(
        "Fault switch: {kind}\nfault currents {:.1} / {:.1} / {:.1} A{}",
        i[0].value(),
        i[1].value(),
        i[2].value(),
        if open { "\n(cleared: the breaker is open)" } else { "" }
    )
}

fn lamp_bank(ac: &Ac, k: usize) -> String {
    let Some(l) = ac.net.get(ac.lamps) else { return String::new() };
    let (i, p) = (l.currents().get(k).map_or(0.0, |a| a.value()), l.powers().get(k).map_or(0.0, |w| w.value()));
    format!(
        "Lamp bank L{}: 3 kW resistive at 231 V\n{:.1} V, {i:.2} A, {:.2} kW",
        k + 1,
        ac.phase_voltage(k).abs(),
        p / 1e3
    )
}

fn load(ac: &Ac, h: kn_net::Handle<kn_net::ac::Load>, name: &str) -> String {
    let Some(l) = ac.net.get(h) else { return String::new() };
    let p: f64 = l.powers().iter().map(|w| w.value()).sum();
    let i = l.currents();
    format!(
        "{name}\n{}\n{:.1} / {:.1} / {:.1} A, {:.2} kW",
        if l.on[0] { "on" } else { "off" },
        i[0].value(),
        i[1].value(),
        i[2].value(),
        p / 1e3
    )
}

fn line(ac: &Ac, n: usize, name: &str) -> String {
    let Some(l) = ac.lines.get(n).and_then(|h| ac.net.get(*h)) else { return String::new() };
    let i = l.currents().map(|a| a.value());
    let loss: f64 = l.losses().iter().map(|w| w.value()).sum();
    let neutral = if n == 2 { format!("  N {:.2} A", i[3]) } else { String::new() };
    let t = |k: usize| ac.line_temperature(n, k).to_celsius();
    format!(
        "{name}\nL1 {:.2} A  L2 {:.2} A  L3 {:.2} A{neutral}\n{loss:.1} W lost, conductors {:.1} / {:.1} / {:.1} °C",
        i[0],
        i[1],
        i[2],
        t(0),
        t(1),
        t(2)
    )
}
