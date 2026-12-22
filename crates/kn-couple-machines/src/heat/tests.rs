use kn_electric_machine::thermal::InsulationClass;
use kn_net_ac::{MotorCircuit, Source};
use kn_net_core::{Domain, Node, PortMotion};
use kn_units::{Henries, Kelvin, Ohms, Radians, RadiansPerSecond, Volts};

use super::*;

const DT: Seconds = Seconds::new(1.0 / 240.0);
const OMEGA: f64 = 2.0 * core::f64::consts::PI * 50.0;
/// AC-04's motor, 15 kW: its winding resistance and heat capacity, `1,708.2 × 19,360 / 12,565.2` J/K.
const R1: f64 = 0.35;
const SIZE: f64 = 19_360.0 / 12_565.2;

fn celsius(c: f64) -> Kelvin {
    Kelvin::from_celsius(c).unwrap()
}

/// The motor on a stiff 400 V supply in star, and its heat from 40 °C, turning at `rate`.
fn bench(rate: f64) -> (Network<Complex>, MotorHeat, Handle<Fault>) {
    let mut net = Network::<Complex>::default();
    let [a, b, c, star] = [0; 4].map(|_| net.node(Domain::Electric));
    let supply = [a, b, c, Node::REFERENCE];
    net.add(Source::balanced(supply, Volts::new(400.0 / 3.0_f64.sqrt()), 0.0, Ohms::new(1e-6), Henries::new(1e-9)));
    net.set_frequency(RadiansPerSecond::new(OMEGA));
    let ohms = Ohms::new;
    let circuit = MotorCircuit {
        r1: ohms(R1),
        x1: ohms(0.85),
        r2: ohms(0.30),
        x2: ohms(0.85),
        outer: None,
        xm: ohms(28.0),
        rc: None,
        poles: 4,
        rated: RadiansPerSecond::new(OMEGA),
    };
    let motor = net.add(InductionMotor::star([a, b, c, star], circuit));
    net.set_motion(motor, PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(rate) });
    let burns = net.add(Fault::new(supply).through(ohms(0.5 * R1)));
    let rated = Losses { copper: Watts::new(711.0), core: Watts::ZERO, rotor: Watts::new(463.0) };
    let speed = RadiansPerSecond::new(0.972 * OMEGA / 2.0);
    let classes = (InsulationClass::F, InsulationClass::B);
    let heat = MachineHeat::enclosed(SIZE, (&rated, speed), classes, celsius(40.0));
    (net, MotorHeat::new(heat, motor, Some(burns)), burns)
}

fn step(net: &mut Network<Complex>, heat: &mut MotorHeat) -> Status {
    net.step(DT).unwrap();
    heat.step(net, DT)
}

/// Locked, its winding warms as its `3 I² R₁` into its own copper: by hand from the motor's locked current, `C dT/dt =
/// 3 I² R₂₀ (1 + α (T − 20))`, an exponential of rate `b = 3 I² R₂₀ α / C`, over two seconds, before the iron takes much.
/// The hand's current is the mean of the run's, which falls a little as the winding warms.
#[test]
fn a_locked_motors_winding_warms_as_its_copper_loss_into_its_copper() {
    let (mut net, mut heat, _) = bench(0.0);
    let (mut square, mut steps) = (0.0, 0.0);
    while steps < 480.0 {
        step(&mut net, &mut heat);
        square += net.get(heat.motor).unwrap().currents()[0].value().powi(2);
        steps += 1.0;
    }
    let (watts, alpha, c) = (3.0 * square / steps * R1, 0.003_93, 1_708.2 * SIZE);
    let b = watts * alpha / c;
    let hand = 20.0 + ((1.0 + 20.0 * alpha) * (2.0 * b).exp() - 1.0) / alpha;
    let winding = heat.heat().winding().to_celsius();
    println!("{:.1} A: {winding:.2} °C, by hand {hand:.2}", (square / steps).sqrt());
    assert!(((winding - 40.0) / (hand - 40.0) - 1.0).abs() < 0.02, "{winding} °C against {hand}");
}

/// Left locked it burns through 30 K past its insulation's 155 °C: by the copper alone, the rate above gives 17 s from 40 °C, and
/// the iron's share some more. Its winding then shorts to its frame: 230 V through half of it.
#[test]
fn a_motor_left_locked_burns_out_and_shorts_to_its_frame() {
    let (mut net, mut heat, burns) = bench(0.0);
    let mut time = 0.0;
    while step(&mut net, &mut heat) != Status::Failed {
        time += DT.value();
        assert!(time < 60.0, "{:?}", heat.heat());
    }
    println!("burnt after {time:.1} s, frame at {:.1} °C", heat.heat().frame().to_celsius());
    assert!((15.0..20.0).contains(&time), "{time} s");
    net.step(DT).unwrap();
    let short = net.get(burns).unwrap().currents()[0].value();
    assert!((short / (400.0 / 3.0_f64.sqrt() / (0.5 * R1)) - 1.0).abs() < 0.01, "{short} A");
}

/// Turning its full load for hours it warms to class B's 80 K, near enough: a hot cage slips more for the same torque, in the
/// proportion its resistance rose, and loses more for it.
#[test]
fn a_motor_at_full_load_warms_to_its_rated_rise_and_slips_more() {
    const LOAD: f64 = 82.367;
    let (mut net, mut heat, _) = bench(0.972 * OMEGA / 2.0);
    let mut slip = 0.028;
    let mut at_load = |hours: f64| {
        for _ in 0..1_000 {
            net.step(DT).unwrap();
            heat.step(&mut net, Seconds::new(3.6 * hours));
            slip *= LOAD / net.get(heat.motor).unwrap().torque().value();
            let rate = RadiansPerSecond::new((1.0 - slip) * OMEGA / 2.0);
            net.set_motion(heat.motor, PortMotion::Turning { angle: Radians::ZERO, rate });
        }
        let (winding, frame) = (heat.heat().winding().to_celsius(), heat.heat().frame().to_celsius());
        let lost: f64 = net.get(heat.motor).unwrap().losses().iter().map(|w| w.value()).sum();
        (slip, winding - 40.0, frame, heat.gives(&net).value() / lost, heat.heat().status())
    };
    let cold = at_load(1e-6);
    let warm = at_load(10.0);
    println!("cold {cold:?}\nwarm {warm:?}");
    let (cage, stator) = ((1.0 + 0.004_03 * (warm.2 - 20.0)) / (1.0 + 0.004_03 * 20.0), warm.0 / cold.0);
    assert!((stator / cage - 1.0).abs() < 0.03, "slips {stator} times as much, its cage {cage} times the resistance");
    assert!((warm.1 / 80.0 - 1.0).abs() < 0.08, "{} K", warm.1);
    assert!((warm.3 - 1.0).abs() < 1e-3, "{}", warm.3);
}
