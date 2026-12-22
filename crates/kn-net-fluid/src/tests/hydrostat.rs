//! The closed-loop hydrostatic transmission and its swash-plate units against hand calculation (Merritt, *Hydraulic
//! Control Systems*, 1967, §3.10, §4.4; Wilson's losses as McCandlish & Dorey 1984 give them).

use kn_units::{CubicMeters, CubicMetersPerRadian, Pascals, Radians, RadiansPerSecond, Seconds, SquareMeters};

use super::close;
use crate::{HYDRAULIC_OIL, Hydrostat, HydrostatSpec, SwashSpec, SwashUnit, Tank};
use kn_net_core::{Ctx, Domain, Element, Handle, Network, Node, PortMotion};

const TAU: f64 = core::f64::consts::TAU;
/// Rated speed, rad/s: 2,500 rpm.
const RATED: f64 = 2500.0 * TAU / 60.0;
/// Rated pressure, Pa.
const P: f64 = 350e5;
const H: Seconds = Seconds::new(1.0 / 240.0);

/// A 45 cc unit, 94 % hydromechanical and leaking 5 % at 350 bar and 2,500 rpm, over centre in 0.5 s.
fn unit() -> SwashSpec {
    SwashSpec {
        displacement: CubicMetersPerRadian::from_cc_per_rev(45.0),
        efficiency: 0.94,
        slip: 0.05,
        rated: Pascals::new(P),
        rated_speed: RATED,
        swing: Seconds::new(0.5),
    }
}

/// At its rated point the pump takes `D Δp / η` and at a quarter stroke `D Δp (¼ + 1/η − 1)`: its friction does not
/// go with its stroke, so its efficiency falls from 94 % to 79.7 %. Turned by its oil it gives `D Δp (1 − (1/η − 1))`.
#[test]
fn a_units_friction_does_not_go_with_its_stroke() {
    let ctx = Ctx { dt: H, omega: RadiansPerSecond::ZERO };
    let d = 45e-6 / TAU;
    let lost = 1.0 / 0.94 - 1.0;
    let torque = |stroke: f64, v: [f64; 2], rate: f64| {
        let mut u = SwashUnit::new(Node::REFERENCE, Node::REFERENCE, &unit()).at_stroke(stroke);
        u.set_motion(rate, 0.0);
        -u.effort(&ctx, &v)
    };
    assert!(close(torque(1.0, [0.0, P], RATED), d * P / 0.94, 1e-9));
    let quarter = torque(0.25, [0.0, P], RATED);
    assert!(close(quarter, d * P * (0.25 + lost), 1e-9), "{quarter}");
    let efficiency = 0.25 * d * P / quarter;
    assert!((efficiency - 0.797).abs() < 1e-3, "{efficiency}");
    assert!(close(torque(1.0, [P, 0.0], RATED), -d * P * (1.0 - lost), 1e-9));
    // Over centre the same shaft drives its oil the other way, against the same torque.
    assert!(close(torque(-1.0, [P, 0.0], RATED), d * P / 0.94, 1e-9));
}

/// The loop with its two shafts turned at set speeds.
struct Loop {
    net: Network<f64>,
    drive: Hydrostat,
    /// The pump's shaft's and the motor's, rad/s, and the angles they have reached.
    rates: [f64; 2],
    angles: [f64; 2],
}

impl Loop {
    fn new(rates: [f64; 2]) -> Self {
        let mut net = Network::<f64>::default();
        let tank = net.node(Domain::Hydraulic);
        let store = CubicMeters::new(0.04);
        net.add(Tank::new(tank, SquareMeters::new(0.1), CubicMeters::new(0.05), store, HYDRAULIC_OIL));
        let spec = HydrostatSpec {
            pump: unit(),
            motor: unit(),
            charge: CubicMetersPerRadian::from_cc_per_rev(10.0),
            charge_pressure: Pascals::from_bar(25.0),
            relief: Pascals::from_bar(400.0),
            line: CubicMeters::new(1e-3),
            bypass: SquareMeters::new(4e-5),
            fluid: HYDRAULIC_OIL,
        };
        let drive = Hydrostat::new(&mut net, tank, &spec);
        Self { net, drive, rates, angles: [0.0; 2] }
    }

    fn turn<T: Element<f64>>(net: &mut Network<f64>, h: Handle<T>, rate: f64, angle: f64) {
        net.set_motion(h, PortMotion::Turning { angle: Radians::new(angle), rate: RadiansPerSecond::new(rate) });
    }

    fn run(&mut self, seconds: f64) {
        let mut left = seconds;
        while left > 0.0 {
            for (a, r) in self.angles.iter_mut().zip(self.rates) {
                *a += r * H.value();
            }
            Self::turn(&mut self.net, self.drive.pump, self.rates[0], self.angles[0]);
            Self::turn(&mut self.net, self.drive.charge, self.rates[0], self.angles[0]);
            Self::turn(&mut self.net, self.drive.motor, self.rates[1], self.angles[1]);
            assert!(self.net.step(H).unwrap().converged);
            left -= H.value();
        }
    }

    fn bar(&self, k: usize) -> f64 {
        self.net.potential(self.drive.lines[k]) / 1e5
    }

    /// The torques its two units take from their shafts, N·m.
    fn torques(&self) -> [f64; 2] {
        [self.drive.pump, self.drive.motor].map(|u| self.net.get(u).unwrap().torque().value())
    }

    /// The power its three shafts put in, W.
    fn input(&self) -> f64 {
        let [p, m] = self.torques();
        let c = self.net.get(self.drive.charge).unwrap().torque().value();
        (p + c) * self.rates[0] + m * self.rates[1]
    }
}

/// At half stroke and 2,000 rpm the pump moves 45 L/min; a motor let turn at 970 rpm swallows 43.65 of it, and the
/// line stands where the rest leaks away. Each unit leaks 5 % of its 112.5 L/min at 350 bar, half across and half to
/// its case, so with the low line at the charge relief's 25 bar and its override less the check's 0.3, the high line at
/// `p` leaks `G (2 p − p₀)` = 1.35 L/min (the shut relief and check pass 3 mL/min more, 0.16 % of `p`). Ahead, astern,
/// and with the motor overrun by its load, when the other line is the high one and the pump drives the engine.
#[test]
fn the_line_stands_where_the_leaks_take_what_the_motor_does_not() {
    let litre = 1e-3 / 60.0;
    let g = 0.05 * 112.5 * litre / P;
    for (stroke, sign) in [(0.5, 1.0), (-0.5, -1.0)] {
        let speed = 2000.0 * TAU / 60.0;
        let mut l = Loop::new([speed, sign * 970.0 * TAU / 60.0]);
        l.drive.drive(&mut l.net, stroke);
        l.run(3.0);
        let (high, low) = if sign > 0.0 { (l.bar(0), l.bar(1)) } else { (l.bar(1), l.bar(0)) };
        let want = (1.35 * litre / g + low * 1e5) / 2.0 / 1e5;
        eprintln!("stroke {stroke}: high {high:.2} bar (by hand {want:.2}), low {low:.2}, {:?}", l.torques());
        assert!((high / want - 1.0).abs() < 2e-3, "{high} bar against {want}");
        assert!((25.0..27.5).contains(&low), "low line {low} bar");
        let (input, heat) = (l.input(), l.drive.heat(&l.net));
        assert!((input / heat - 1.0).abs() < 1e-6, "{input} W in, {heat} W of heat");
        l.rates[1] = sign * 1030.0 * TAU / 60.0;
        l.run(2.0);
        let across = sign * l.drive.across(&l.net).value();
        let [pump, motor] = l.torques();
        // As much too fast as it was slow, the other line stands where the one did.
        assert!((across / 1e5 / (low - high) - 1.0).abs() < 0.01, "overrun: {across} Pa against {low} - {high} bar");
        assert!(pump < 0.0 && sign * motor > 0.0, "overrun: {pump}, {motor} N·m");
    }
}

/// Its motor stalled at full stroke: the line stands at its relief's 400 bar over the gallery and the override of what
/// it passes, and all the engine's power is heat.
#[test]
fn a_stalled_drive_blows_its_reliefs() {
    let mut l = Loop::new([RATED, 0.0]);
    l.drive.drive(&mut l.net, 1.0);
    l.run(2.0);
    let over = l.bar(0) - l.net.potential(l.drive.gallery) / 1e5;
    let blown = l.drive.blown(&l.net).value() * 6e4;
    let want = 400.0 * (1.0 + 0.1 * blown / 112.5);
    eprintln!("stalled: {over:.1} bar over the gallery, {blown:.1} L/min blown, {:.1} kW", l.input() / 1e3);
    assert!((over - want).abs() < 0.2, "{over} bar against {want}");
    assert!((l.input() / l.drive.heat(&l.net) - 1.0).abs() < 1e-6);
}

/// Towed with its engine dead: its motor pumps into a pump that stands still and the line goes to its relief, and with
/// the bypass open it turns against its own friction and the bypass's drop alone.
#[test]
fn a_dead_machine_is_held_until_its_bypass_is_opened() {
    let mut l = Loop::new([0.0, 300.0 * TAU / 60.0]);
    l.run(2.0);
    let held = l.torques()[1];
    l.drive.tow(&mut l.net, true);
    l.run(2.0);
    let towed = l.torques()[1];
    eprintln!("towed at 300 rpm: {held:.1} N·m shut, {towed:.1} open; lines {:.2} and {:.2} bar", l.bar(0), l.bar(1));
    assert!(held > 200.0 && towed < 0.05 * held, "{held} N·m shut, {towed} open");
}
