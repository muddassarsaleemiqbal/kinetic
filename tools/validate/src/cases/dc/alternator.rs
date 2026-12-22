//! DC-14: a vehicle alternator's six-diode bridge with a diode gone.

use kn_net_core::{Network, Node, PortMotion};
use kn_net_dc::{Alternator, DiodeFault, Saturation};
use kn_units::{Amps, Henries, Ohms, Radians, RadiansPerSecond, VoltSecondsPerRadian};

use super::DT;
use crate::case::{Run, beside};
use crate::rig::{Emf, electric, read, run};

/// The machine: its volt-seconds, its stator and pole pairs, its field and the field's knee, on this bus, V.
const K: f64 = 0.164;
const STATOR: (f64, f64, u8) = (0.05, 2.8e-4, 6);
const FIELD: (f64, f64) = (3.0, 0.3);
const KNEE: f64 = 3.0;
const BUS: f64 = 14.0;
/// The speeds, rpm: a fast idle, the road, and flat out.
const SPEEDS: [f64; 3] = [1500.0, 3000.0, 6000.0];

/// Its mean current and the current's swing at `rpm`, its regulator full on (the bus under its set point).
fn output(rpm: f64, fault: Option<DiodeFault>) -> Result<(f64, f64), String> {
    let mut net = Network::<f64>::default();
    let [bus] = electric(&mut net);
    net.add(Emf::new(bus, Node::REFERENCE, BUS));
    let saturation = Saturation { saturated: 1.0, knee: Amps::new(KNEE), residual: 0.0 };
    let mut a = Alternator::new(
        (bus, Node::REFERENCE),
        VoltSecondsPerRadian::new(K),
        (Ohms::new(STATOR.0), Henries::new(STATOR.1), STATOR.2),
        (Ohms::new(FIELD.0), Henries::new(FIELD.1), saturation),
    );
    a.set_diode_fault(fault);
    let a = net.add(a);
    let rate = RadiansPerSecond::new(rpm * core::f64::consts::PI / 30.0);
    net.set_motion(a, PortMotion::Turning { angle: Radians::ZERO, rate });
    run(&mut net, DT, 3.0)?;
    let a = read(&net, a)?;
    Ok((a.current().value(), a.ripple().swing.value()))
}

/// What a bridge with a diode gone gives, as shares of the sound one's mean current. The engine's laws are fitted to
/// the switched bridge, so they are held to it at three speeds: the shares to 5 points, the swings to 12.
pub(super) fn bridge() -> Run {
    let [idle, road, flat] = SPEEDS;
    let of = |rpm: f64, fault| -> Result<(f64, f64), String> {
        let (sound, (mean, swing)) = (output(rpm, None)?.0, output(rpm, fault)?);
        Ok((mean / sound, swing / sound))
    };
    let open = Some(DiodeFault::Open);
    let (a, b, c, d) = (of(idle, open)?, of(road, open)?, of(flat, open)?, of(road, Some(DiodeFault::Shorted))?);
    Ok(vec![
        beside("sound_swing", of(road, None)?.1, 0.13, 0.05, "of its mean"),
        beside("open_idle", a.0, 0.64, 0.05, "of sound"),
        beside("open_road", b.0, 0.87, 0.05, "of sound"),
        beside("open_flat", c.0, 1.01, 0.05, "of sound"),
        beside("open_idle_swing", a.1, 1.02, 0.12, "of sound"),
        beside("open_road_swing", b.1, 1.33, 0.12, "of sound"),
        beside("open_flat_swing", c.1, 1.62, 0.12, "of sound"),
        beside("shorted_road", d.0, 0.19, 0.06, "of sound"),
        beside("shorted_road_swing", d.1, 0.5, 0.12, "of sound"),
    ])
}

/// Each bridge on its own bus: three phases in star behind their resistance and reactance, six rectifiers of about
/// 0.9 V, and the first of the upper three whole, gone, or a milliohm.
pub(super) fn deck() -> String {
    let flux = libm::tanh(BUS / FIELD.0 / KNEE);
    let mut out = String::from(".model rect D(IS=1n N=1.5)\n.options reltol=1e-4 method=gear\n");
    let mut asks = String::new();
    for (speed, rpm) in ["idle", "road", "flat"].into_iter().zip(SPEEDS) {
        let rate = rpm * core::f64::consts::PI / 30.0;
        let peak = K * flux * rate / 3.0_f64.sqrt();
        let hertz = f64::from(STATOR.2) * rpm / 60.0;
        for (state, first) in [("s", "D{n}7 {n}n1 {n}b rect"), ("o", ""), ("x", "R{n}7 {n}n1 {n}b 1m")] {
            let n = format!("{speed}{state}");
            out.push_str(&format!("V{n}b {n}b 0 DC {BUS}\nR{n}s {n}s 0 1meg\n{}\n", first.replace("{n}", &n)));
            for (k, lag) in [(1, 0.0), (2, -120.0), (3, 120.0)] {
                out.push_str(&format!(
                    "V{n}{k} {n}e{k} {n}s SIN(0 {peak} {hertz} 0 0 {lag})\nR{n}{k} {n}e{k} {n}l{k} {}\n\
                     L{n}{k} {n}l{k} {n}n{k} {}\nD{n}{k} 0 {n}n{k} rect\n",
                    STATOR.0, STATOR.1
                ));
                if k > 1 {
                    out.push_str(&format!("D{n}{} {n}n{k} {n}b rect\n", k + 3));
                }
            }
            asks.push_str(&format!(
                "meas tran m{n} AVG i(v{n}b) FROM=0.04 TO=0.06\nmeas tran p{n} PP i(v{n}b) FROM=0.04 TO=0.06\n"
            ));
        }
        asks.push_str(&format!(
            "let a = m{speed}o/m{speed}s\nlet b = p{speed}o/m{speed}s\nlet c = m{speed}x/m{speed}s\n\
             let d = p{speed}x/m{speed}s\nlet e = p{speed}s/m{speed}s\n\
             echo kn open_{speed} $&a\necho kn open_{speed}_swing $&b\necho kn shorted_{speed} $&c\n\
             echo kn shorted_{speed}_swing $&d\n"
        ));
        if speed == "road" {
            asks.push_str("echo kn sound_swing $&e\n");
        }
    }
    format!("{out}.tran 10u 0.06 0.04 10u\n.control\nrun\n{asks}quit\n.endc\n")
}
