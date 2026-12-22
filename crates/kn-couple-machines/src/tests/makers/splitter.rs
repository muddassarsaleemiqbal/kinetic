//! MKR-03: a log splitter: a 4.8 kW petrol engine at 3,600 rpm turning a two-stage gear pump, 11.5 cc/rev of which 8.5 is
//! let go past 45 bar, on a 4 in by 24 in cylinder with a 1¾ in rod, relieved at 207 bar.

use kn_net_core::{Domain, Handle, Network, PortDrive, PortMotion};
use kn_net_fluid::{
    Check, Counterbalance, Cylinder, DirectionalValve, HYDRAULIC_OIL, Hose, Pump, Relief, Tank, Volume,
};
use kn_units::{
    CubicMeters, CubicMetersPerRadian, CubicMetersPerSecond, Meters, MetersPerSecond, Pascals, Radians,
    RadiansPerSecond, Seconds, SquareMeters,
};

use super::close;

/// 240 a second, as a lab steps it.
const DT: f64 = 1.0 / 240.0;
/// 3,600 rpm.
const SPEED: f64 = 120.0 * core::f64::consts::PI;
const BORE: f64 = 0.1016;
const ROD: f64 = 0.044_45;
const STROKE: f64 = 0.6096;
/// The two stages, cc/rev, and the share of its delivery each leaks at its own highest pressure.
const STAGES: [f64; 2] = [8.5, 3.0];
const SLIP: f64 = 0.08;
/// The pressures the big stage is let go at and the relief holds, bar.
const SHIFT: f64 = 45.0;
const RELIEF: f64 = 207.0;
/// The pump's hydromechanical efficiency.
const MECHANICAL: f64 = 0.88;

struct Splitter {
    net: Network<f64>,
    pumps: [Handle<Pump>; 2],
    valve: Handle<DirectionalValve>,
    cylinder: Handle<Cylinder>,
    /// The wedge's speed and travel.
    motion: (f64, f64),
}

/// The splitter, its wedge home and its valve centred. The big stage reaches the valve through a check valve and is let go
/// by an unloader on the valve's pressure: a counterbalance valve with its pilot there, at three to one, which is the same
/// valve by another name.
fn splitter() -> Splitter {
    let oil = HYDRAULIC_OIL;
    let mut net = Network::<f64>::default();
    let [tank, inlet, big, p, t, a, b, cap, rod] = core::array::from_fn(|_| net.node(Domain::Hydraulic));
    net.add(Tank::new(tank, SquareMeters::new(0.1), CubicMeters::new(0.03), CubicMeters::new(0.02), oil));
    net.add(Hose::new(tank, inlet, Meters::new(0.032), Meters::new(0.5), oil));
    let [large, small] = STAGES.map(CubicMetersPerRadian::from_cc_per_rev);
    let shift = Pascals::from_bar(SHIFT);
    let relief = Pascals::from_bar(RELIEF);
    let pumps = [
        net.add(Pump::new(inlet, big, large, MECHANICAL, SLIP, shift, SPEED)),
        net.add(Pump::new(inlet, p, small, MECHANICAL, SLIP, relief, SPEED)),
    ];
    let flow = CubicMetersPerSecond::from_liters_per_minute(60.0);
    net.add(Check::new(big, p, Pascals::from_bar(1.0), flow));
    let unloader = [tank, big, p];
    // It cracks 1.5 bar early: by 45 it passes the whole stage.
    let cracks = (shift - Pascals::from_bar(1.5)) * 4.0;
    net.add(Counterbalance::new(unloader, cracks, 3.0, SquareMeters::new(400e-6), flow, oil));
    // It cracks 2 bar under what its gauge reads with the small stage going over it.
    let cracking = relief - Pascals::from_bar(2.0);
    net.add(Relief::new(p, tank, cracking, CubicMetersPerSecond::from_liters_per_minute(100.0)));
    let valve = net.add(DirectionalValve::new([p, t, a, b], SquareMeters::new(80e-6), oil));
    let half_inch = Meters::new(0.0127);
    net.add(Hose::new(t, tank, Meters::new(0.019), Meters::new(1.0), oil));
    net.add(Hose::new(a, cap, half_inch, Meters::new(1.2), oil));
    net.add(Hose::new(b, rod, half_inch, Meters::new(0.6), oil));
    for n in [big, p, a, b, cap, rod] {
        net.add(Volume::new(n, CubicMeters::new(1e-4), oil));
    }
    let cylinder = net.add(Cylinder::new(cap, rod, Meters::new(BORE), Meters::new(ROD), Meters::new(STROKE), oil));
    for pump in pumps {
        net.set_motion(pump, PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(SPEED) });
    }
    Splitter { net, pumps, valve, cylinder, motion: (0.0, 0.0) }
}

impl Splitter {
    /// One step with its 60 kg wedge against `load` newtons of wood; the beam's ends stop it.
    fn step(&mut self, load: f64) {
        let (v, x) = self.motion;
        let sliding = |x: f64, v: f64| PortMotion::Sliding { travel: Meters::new(x), rate: MetersPerSecond::new(v) };
        self.net.set_motion(self.cylinder, sliding(x, v));
        self.net.solve(Seconds::new(DT)).unwrap();
        let Some(PortDrive::Force { force, damping }) = self.net.drive(self.cylinder) else { panic!("no drive") };
        // The wood only pushes back; the wedge drags a little on its beam.
        let drag = if v < 0.0 { -200.0 } else { 200.0 };
        let rate = (60.0 * v + DT * (force.value() - load - drag)) / (60.0 + DT * damping.value());
        let end = (x + rate * DT).clamp(0.0, STROKE);
        let mean = (end - x) / DT;
        self.net.set_motion(self.cylinder, sliding(end, mean));
        self.net.commit();
        self.motion = (if (0.0..STROKE).contains(&end) && end > 0.0 { rate } else { 0.0 }, end);
    }

    /// The seconds the empty wedge takes to its other end with the valve thrown to `command`, and the mean pressure at each
    /// pump's outlet over the stroke, bar.
    fn stroke(&mut self, command: f64) -> (f64, f64) {
        self.net.get_mut(self.valve).unwrap().command = command;
        let home = if command > 0.0 { STROKE } else { 0.0 };
        let (mut t, mut sum) = (0.0, 0.0);
        while (self.motion.1 - home).abs() > 1e-6 {
            self.step(0.0);
            t += DT;
            sum += self.net.get(self.pumps[1]).unwrap().rise().value() / 1e5 * DT;
            assert!(t < 30.0, "the wedge stopped at {} m", self.motion.1);
        }
        (t, sum / t)
    }

    /// What the engine gives the pumps, kW.
    fn shaft(&self) -> f64 {
        self.pumps.iter().map(|&p| self.net.get(p).unwrap().torque().value() * SPEED / 1e3).sum()
    }
}

/// Its delivery at `bar`, L/min: each stage's displacement less what leaks at that pressure.
fn delivery(bar: f64) -> f64 {
    let [big, small] = STAGES;
    (big * (1.0 - SLIP * bar / SHIFT) + small * (1.0 - SLIP * bar / RELIEF)) * 3.6
}

/// The empty cycle: 4.942 L out and 3.996 L back. A gear pump's 0.92 is its leak, which follows its pressure, so an empty
/// stroke gets nearly the whole 41.4 L/min and is a little quicker than the 7.79 and 6.30 s that 0.92 of it gives. 3 % of
/// the volumes over the delivery at the stroke's own pressure, with the valve's 60 ms.
#[test]
fn mkr_03_the_empty_wedge_goes_out_and_back_in_its_pumps_time() {
    let area = core::f64::consts::PI * BORE * BORE / 4.0;
    let ring = area - core::f64::consts::PI * ROD * ROD / 4.0;
    let mut s = splitter();
    let (out, high) = s.stroke(1.0);
    let (back, low) = s.stroke(-1.0);
    let want = [(area, high), (ring, low)].map(|(a, bar)| a * STROKE * 6e4 / delivery(bar) + 0.06);
    println!(
        "out {out:.2} s at {high:.1} bar (by hand {:.2}), back {back:.2} s at {low:.1} bar ({:.2})",
        want[0], want[1]
    );
    assert!(close(out, want[0], 0.03) && close(back, want[1], 0.03), "{out} and {back} s against {want:?}");
    assert!(out < 7.79 && back < 6.30 && out + back > 12.5, "{out} and {back} s");
}

/// A log that will not split: the wedge stands, the big stage is let go past 45 bar and the small one holds 207 bar over the
/// relief: 167.8 kN, 17 tonnes. The engine gives 3.53 kW just before the shift and 4.23 kW at the stall, `p D ω / η_hm`, both
/// under its 4.8 kW. 2 %.
#[test]
fn mkr_03_a_knotty_log_is_pushed_with_seventeen_tonnes_and_never_stalls_the_engine() {
    let mut s = splitter();
    s.net.get_mut(s.valve).unwrap().command = 1.0;
    // The wood takes 2 MN a metre past 0.2 m.
    let (mut before_shift, mut at) = (0.0, 0.0);
    for _ in 0..240 * 12 {
        s.step((2e6 * (s.motion.1 - 0.2)).max(0.0));
        let rise = s.net.get(s.pumps[0]).unwrap().rise().value() / 1e5;
        if rise > at {
            (at, before_shift) = (rise, s.shaft());
        }
    }
    let force = s.net.get(s.cylinder).unwrap().force().value();
    let gauge = s.net.get(s.pumps[1]).unwrap().rise().value() / 1e5;
    let idle = s.net.get(s.pumps[0]).unwrap().rise().value() / 1e5;
    println!(
        "{:.1} kN at {gauge:.1} bar, {:.2} kW; the shift at {at:.1} bar and {before_shift:.2} kW, then {idle:.1} bar",
        force / 1e3,
        s.shaft()
    );
    assert!(close(force, 167.8e3, 0.02) && close(gauge, RELIEF, 0.02), "{force} N at {gauge} bar");
    assert!(close(at, SHIFT, 0.02) && idle < 5.0, "the big stage was let go at {at} bar, then ran at {idle}");
    assert!(close(before_shift, 3.53, 0.02), "{before_shift} kW at the shift");
    assert!(close(s.shaft(), 4.23, 0.02) && s.shaft() < 4.8, "{} kW at the stall", s.shaft());
}
