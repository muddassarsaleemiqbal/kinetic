//! What hovering over each part of the fuel and coolant bench reads.

use kn_physics::World;

use super::{CABLE_NAMES, COOLANT_NAMES, FUEL_NAMES, Thermal, probe, rpm};

/// Kelvin as degrees Celsius.
fn c(k: f64) -> f64 {
    k - 273.15
}

/// The reading for the part under the cursor, `p` its probe.
pub(super) fn read(t: &Thermal, world: &World, p: u16) -> String {
    let net = &t.net;
    match p {
        probe::FUEL_TANK => net.get(t.fuel_tank).map_or_else(String::new, |k| {
            format!("Diesel tank: 50 L\n{:.2} L, level {:.0} mm", k.contents().to_liters(), k.level().value() * 1e3)
        }),
        probe::BATTERY => net.get(t.battery).map_or_else(String::new, |b| {
            format!(
                "Battery: 12 V lead-acid, 60 Ah\nterminals {:.2} V, {:.2} A out",
                b.terminal_voltage().value(),
                b.current().value()
            )
        }),
        probe::SWITCHES => {
            let on = |n: usize| t.switches.get(n).and_then(|h| net.get(*h)).is_some_and(|s| s.closed);
            let word = |b: bool| if b { "on" } else { "off" };
            format!("Switches\nburner (O): {}\ncoolant pump (L): {}", word(on(0)), word(on(1)))
        }
        probe::BURNER_MOTOR | probe::COOLANT_MOTOR => {
            let n = usize::from(p == probe::COOLANT_MOTOR);
            let name = if n == 0 {
                "Burner motor: DC, k = 0.035 V·s/rad"
            } else {
                "Coolant pump motor: DC, k = 0.06 V·s/rad"
            };
            let w = t.ports.get(2 * n).map_or(0.0, |port| Thermal::rate(world, port));
            t.motors.get(n).and_then(|h| net.get(*h)).map_or_else(String::new, |m| {
                format!("{name}\n{:.2} A, {:.3} N·m, {:.0} rpm", m.current().value(), m.torque().value(), rpm(w))
            })
        }
        probe::FUEL_PUMP | probe::GAUGE_FUEL => {
            let pump = net.get(t.fuel_pump);
            let reg = net.get(t.regulator);
            format!(
                "Fuel pump: 0.24 cc/rev, regulator 10 bar\n{:.1} L/h delivered, at {:.2} bar\nregulator returns {:.1} L/h\n{:.3} N·m on its shaft",
                pump.map_or(0.0, |x| x.flow().value() * 3.6e6),
                net.potential(t.fuel_node) / 1e5,
                reg.map_or(0.0, |r| r.flow().value() * 3.6e6),
                pump.map_or(0.0, |x| x.torque().value())
            )
        }
        probe::BURNER => net.get(t.burner).map_or_else(String::new, |b| {
            let mut s = format!(
                "Burner: 0.4 gph nozzle (EN 293)\nburning {:.2} L/h of diesel\nheat {:.2} kW into the jacket",
                b.flow().value() * 3.6e6,
                b.heat().value() / 1e3
            );
            if let Some(lit) = t.run.lit {
                s.push_str(&format!("\nlit for {:.1} s", t.run.time - lit));
            }
            s
        }),
        probe::JACKET | probe::GAUGE_JACKET => {
            let tj = t.temperature(t.heat.jacket);
            let lost = t.heat.net.get(t.heat.lagging).map_or(0.0, |x| x.flow().value());
            format!("Water jacket: 3 kg coolant, 8 kg steel\n{:.1} °C, losing {lost:.0} W through its lagging", c(tj))
        }
        probe::THERMOSTAT => net.get(t.thermostat).map_or_else(String::new, |th| {
            let mut s = format!(
                "Thermostat: wax, opens 82 °C, full 95 °C\nwax {:.1} °C, {:.0} % open\npassing {:.2} L/min",
                th.wax().to_celsius(),
                th.opening() * 100.0,
                th.flow().to_liters_per_minute()
            );
            if let Some(at) = t.run.opened {
                s.push_str(&format!("\nbegan to open at t = {at:.1} s"));
            }
            s
        }),
        probe::RADIATOR | probe::GAUGE_RADIATOR => {
            let tr = t.temperature(t.heat.radiator);
            let shed = t.heat.net.get(t.heat.fins).map_or(0.0, |x| x.flow().value());
            let q = net.get(t.core).map_or(0.0, |h| h.flow().to_liters_per_minute());
            format!(
                "Radiator: UA 350 W/K\n{:.1} °C, {q:.2} L/min through it\nshedding {:.2} kW to the air",
                c(tr),
                shed / 1e3
            )
        }
        probe::COOLANT_PUMP | probe::GAUGE_FLOW => net.get(t.coolant_pump).map_or_else(String::new, |x| {
            format!(
                "Coolant pump: 14 cc/rev\n{:.1} L/min, raising {:.2} bar\n{:.3} N·m on its shaft",
                x.flow().to_liters_per_minute(),
                x.rise().value() / 1e5,
                x.torque().value()
            )
        }),
        probe::EXPANSION => net
            .get(t.expansion)
            .map_or_else(String::new, |k| format!("Expansion tank: 8 L\n{:.2} L of coolant", k.contents().to_liters())),
        p => conductor(t, p),
    }
}

/// A hose's or a cable's reading.
fn conductor(t: &Thermal, p: u16) -> String {
    let net = &t.net;
    match p {
        p if p >= probe::FUEL_SUCTION => {
            let n = usize::from(p - probe::FUEL_SUCTION);
            let (hose, name) = if n < 3 {
                (t.fuel_hoses.get(n), FUEL_NAMES.get(n))
            } else {
                (t.coolant_hoses.get(n - 3), COOLANT_NAMES.get(n - 3))
            };
            match (hose.and_then(|h| net.get(*h)), name) {
                (Some(h), Some(name)) => format!(
                    "{name}\n{:.3} L/min, {:.3} m/s\nmean pressure {:.2} bar",
                    h.flow().to_liters_per_minute(),
                    h.velocity().value(),
                    h.pressure().value() / 1e5
                ),
                _ => String::new(),
            }
        }
        p => {
            let n = usize::from(p.saturating_sub(probe::CABLES));
            match (t.cables.get(n), CABLE_NAMES.get(n)) {
                (Some(cable), Some(name)) => cable.read(net, name),
                _ => String::new(),
            }
        }
    }
}
