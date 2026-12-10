//! DC: a battery, fuse and lamp, and a DC motor on a shaft.

use kn_units::{Amps, Coulombs, Henries, Ohms, Radians, RadiansPerSecond, Seconds, VoltSecondsPerRadian, Volts, Watts};

use crate::{Battery, DcMotor, Fuse, Lamp, Resistor, Switch};
use kn_net_core::{Domain, Network, Node, PortDrive, PortMotion};

/// `true` if `got` is within `tolerance` (a fraction) of `want`.
fn close(got: f64, want: f64, tolerance: f64) -> bool {
    (got - want).abs() <= tolerance * want.abs()
}

const DT: Seconds = Seconds::new(1.0 / 60.0);

/// A 12 V, 60 Ah battery (10 mΩ) feeds a 55 W, 12 V lamp through a 10 A blade fuse and a switch. By hand, the
/// filament settles where its electrical power equals its radiation: iterating `I = E / (R_s + R(T))`,
/// `K (T⁴ − T₀⁴) = I² R(T)` with `E = 12.72 V`, `R_s` = 18.5 mΩ, `R(T) = 2.618 Ω (T/2700 K)^1.2`, gives
/// T = 2,754 K, R = 2.681 Ω and I = 4.712 A. Then a 0.5 Ω fault in parallel draws 28.99 A (the filament cools a
/// little at the lower voltage, to 2.637 Ω), 2.899 times the fuse's rating. From the lamp's steady heat in its
/// element, `θ₀ = 0.4712^2.5`, the fuse's law (ISO 8820-3 bands) opens it after
/// `τ ln((m^a − θ₀) / (m^a − k^a))` = 0.318 s. Tolerances: 0.5 % on the current; the blow time to the step
/// (1/60 s) it falls in.
#[test]
fn a_lamp_lights_and_an_overload_blows_its_fuse_by_its_curve() {
    let mut net = Network::<f64>::default();
    let (pos, fused, switched) = (net.node(Domain::Electric), net.node(Domain::Electric), net.node(Domain::Electric));
    let battery = net.add(Battery::lead_acid(pos, Node::REFERENCE, 6, Ohms::new(0.01), Coulombs::from_amp_hours(60.0)));
    let fuse = net.add(Fuse::blade(pos, fused, Amps::new(10.0)));
    let switch = net.add(Switch::new(fused, switched));
    let lamp = net.add(Lamp::new(switched, Node::REFERENCE, Volts::new(12.0), Watts::new(55.0)));
    net.get_mut(switch).unwrap().closed = true;
    // Half a minute: the fuse's element forgets the switch-on surge (its time constant is 3 s).
    for _ in 0..1800 {
        net.step(DT).unwrap();
    }
    let i = net.get(lamp).unwrap().current().value();
    assert!(close(i, 4.712, 0.005), "lamp current {i} A");
    assert!(close(net.get(battery).unwrap().current().value(), i, 1e-6));
    assert!(!net.get(fuse).unwrap().blown(), "the lamp's switch-on surge must not blow the fuse");
    // The fault.
    let short = net.add(Resistor::new(switched, Node::REFERENCE, Ohms::new(0.5)));
    let mut steps = 0;
    while !net.get(fuse).unwrap().blown() && steps < 600 {
        net.step(DT).unwrap();
        steps += 1;
    }
    let t = net.get(fuse).unwrap().blew_after().unwrap().value();
    let want = 0.318_328;
    assert!(t >= want && t < want + DT.value(), "blew after {t} s, its curve {want} s");
    net.step(DT).unwrap();
    assert!(net.get(lamp).unwrap().current().value().abs() < 1e-6, "the lamp is out");
    assert!(net.get(short).unwrap().current().value().abs() < 1e-6);
}

/// A permanent-magnet motor, k = 0.05 V·s/rad, R = 0.2 Ω, L = 1 mH, straight across the same battery (10 mΩ).
/// By hand (Hughes & Drury, section 3.4): at stall `τ = k E / R` = 0.05 × 12.72 / 0.21 = 3.0286 N·m, and unloaded
/// it runs at `E / k` = 254.4 rad/s. A free 0.01 kg·m² flywheel is driven through the port's drive line, applied
/// implicitly as the multibody solver does, and must run up to that speed. Tolerances 0.01 % and 0.1 %.
#[test]
fn a_dc_motor_has_its_stall_torque_and_no_load_speed() {
    let mut net = Network::<f64>::default();
    let pos = net.node(Domain::Electric);
    net.add(Battery::lead_acid(pos, Node::REFERENCE, 6, Ohms::new(0.01), Coulombs::from_amp_hours(600.0)));
    let k = VoltSecondsPerRadian::new(0.05);
    let motor = net.add(DcMotor::new(pos, Node::REFERENCE, k, Ohms::new(0.2), Henries::new(1e-3)));
    // Held at stall long enough for the inductance's current to settle.
    for _ in 0..30 {
        net.step(DT).unwrap();
    }
    net.solve(DT).unwrap();
    let PortDrive::Torque { torque, .. } = net.drive(motor).unwrap() else { panic!("a motor drives a shaft") };
    net.commit();
    assert!(close(torque.value(), 3.028_571, 1e-4), "stall torque {} N·m", torque.value());
    // Run up a flywheel: J dω/dt = τ₀ − c ω, by backward Euler.
    let (j, mut w, mut angle) = (0.01, 0.0, 0.0);
    for _ in 0..1200 {
        net.set_motion(motor, PortMotion::Turning { angle: Radians::new(angle), rate: RadiansPerSecond::new(w) });
        net.solve(DT).unwrap();
        let PortDrive::Torque { torque, damping } = net.drive(motor).unwrap() else { panic!() };
        w = (j * w + DT.value() * torque.value()) / (j + DT.value() * damping.value());
        angle += w * DT.value();
        net.set_motion(motor, PortMotion::Turning { angle: Radians::new(angle), rate: RadiansPerSecond::new(w) });
        net.commit();
    }
    assert!(close(w, 254.4, 1e-3), "no-load speed {w} rad/s");
}
