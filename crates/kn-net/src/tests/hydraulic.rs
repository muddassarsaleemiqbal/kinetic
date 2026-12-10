//! Hydraulics: a pump, relief valve, directional valve and cylinder.

use kn_units::{
    CubicMeters, CubicMetersPerRadian, CubicMetersPerSecond, Meters, Pascals, Radians, RadiansPerSecond, Seconds,
    SquareMeters,
};

use super::close;
use crate::fluid::{Cylinder, DirectionalValve, HYDRAULIC_OIL, Hose, Pump, Relief, Tank, Volume};
use crate::{Domain, Handle, Network, PortDrive, PortMotion};

/// The coupling step: 240 a second, as the networks lab steps its multibody world.
pub(super) const DT: Seconds = Seconds::new(1.0 / 240.0);
/// 1,500 rpm.
const SPEED: f64 = 50.0 * core::f64::consts::PI;

pub(super) struct Circuit {
    pub(super) net: Network<f64>,
    pub(super) pump: Handle<Pump>,
    pub(super) valve: Handle<DirectionalValve>,
    pub(super) relief: Handle<Relief>,
    pub(super) cylinder: Handle<Cylinder>,
}

/// A 10 cc/rev pump (η_hm = 0.9, no slip) at 1,500 rpm draws from a tank through a suction hose; a relief valve
/// cracks at 150 bar and passes 30 L/min at 165 bar; a 4/3 tandem-centre valve (20 mm² a path) feeds a
/// 50/28 × 500 mm cylinder through 2 m hoses of 10 mm bore.
pub(super) fn circuit() -> Circuit {
    let oil = HYDRAULIC_OIL;
    let mut net = Network::<f64>::default();
    let mut node = || net.node(Domain::Hydraulic);
    let (tank, inlet, p, t, a, b, ca, cb) = (node(), node(), node(), node(), node(), node(), node(), node());
    net.add(Tank::new(tank, SquareMeters::new(0.25), CubicMeters::new(0.1), CubicMeters::new(0.05), oil));
    net.add(Hose::new(tank, inlet, Meters::new(0.02 * 25.0), Meters::new(0.5), oil));
    let d = CubicMetersPerRadian::from_cc_per_rev(10.0);
    let pump = net.add(Pump::new(inlet, p, d, 0.9, 0.0, Pascals::from_bar(150.0), SPEED));
    let rated = CubicMetersPerSecond::from_liters_per_minute(30.0);
    let relief = net.add(Relief::new(p, tank, Pascals::from_bar(150.0), rated));
    let valve = net.add(DirectionalValve::new([p, t, a, b], SquareMeters::new(20e-6), oil));
    net.add(Hose::new(t, tank, Meters::new(0.012), Meters::new(1.0), oil));
    net.add(Hose::new(a, ca, Meters::new(0.01), Meters::new(2.0), oil));
    net.add(Hose::new(b, cb, Meters::new(0.01), Meters::new(2.0), oil));
    // Each hose's oil, a half at each end.
    let hose = CubicMeters::new(core::f64::consts::PI * 0.01 * 0.01 / 4.0);
    for n in [p, a, b, ca, cb] {
        net.add(Volume::new(n, hose, oil));
    }
    let cyl = Cylinder::new(ca, cb, Meters::new(0.05), Meters::new(0.028), Meters::new(0.5), oil);
    let cylinder = net.add(cyl);
    net.set_motion(pump, PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(SPEED) });
    Circuit { net, pump, valve, relief, cylinder }
}

/// One step with the rod's mass `m` against a load `w` (N), integrated by backward Euler with the port's drive
/// line, as the multibody solver does. Returns the new rate and travel.
pub(super) fn step(c: &mut Circuit, m: f64, w: f64, (v, x): (f64, f64), stroke: f64) -> (f64, f64) {
    c.net.set_motion(
        c.cylinder,
        PortMotion::Sliding { travel: Meters::new(x), rate: kn_units::MetersPerSecond::new(v) },
    );
    c.net.solve(DT).unwrap();
    let Some(PortDrive::Force { force, damping }) = c.net.drive(c.cylinder) else { panic!("a cylinder drives a rod") };
    let h = DT.value();
    let mut v1 = (m * v + h * (force.value() - w)) / (m + h * damping.value());
    let mut x1 = x + v1 * h;
    if x1 >= stroke {
        // The end stop: the rod stops there.
        x1 = stroke;
        v1 = 0.0;
    }
    let mean = (x1 - x) / h;
    c.net.set_motion(
        c.cylinder,
        PortMotion::Sliding { travel: Meters::new(x1), rate: kn_units::MetersPerSecond::new(mean) },
    );
    c.net.commit();
    (v1, x1)
}

/// The valve thrown to A: the rod extends at `Q / A` = 2.5e-4 / 1.9635e-3 = 0.1273 m/s against 10 kN (51 bar);
/// the closed lands' leakage at that pressure takes 1.1 % by hand. At the end stop the relief valve holds its
/// pressure line, `150 bar + 15 L/min ÷ (30 L/min / 15 bar)` = 157.5 bar, and the pump takes
/// `T = D p / (2π η_hm)` = 10 cc × 157.5 bar / (2π × 0.9) = 27.85 N·m from its shaft. Tolerances 2 % on the speed
/// (the leakage), 1 % on the pressure and torque, and 4 % on the relief's flow (the closed lands leak 0.4 L/min
/// at 157 bar, by the orifice law).
#[test]
fn a_cylinder_extends_at_q_over_a_and_the_relief_holds_at_the_stop() {
    let mut c = circuit();
    c.net.get_mut(c.valve).unwrap().command = 1.0;
    let mut state = (0.0, 0.0);
    for _ in 0..360 {
        state = step(&mut c, 200.0, 10_000.0, state, 0.5);
    }
    assert!(close(state.0, 0.127_32, 0.02), "extending at {} m/s", state.0);
    while state.1 < 0.5 {
        state = step(&mut c, 200.0, 10_000.0, state, 0.5);
    }
    for _ in 0..480 {
        state = step(&mut c, 200.0, 10_000.0, state, 0.5);
    }
    let rise = c.net.get(c.pump).unwrap().rise().to_bar();
    assert!(close(rise, 157.5, 0.01), "pump at {rise} bar");
    let relieved = c.net.get(c.relief).unwrap().flow().to_liters_per_minute();
    assert!(close(relieved, 15.0, 0.04), "relief passes {relieved} L/min");
    let torque = c.net.get(c.pump).unwrap().torque().value();
    assert!(close(torque, 27.85, 0.01), "pump torque {torque} N·m");
    c.net.solve(DT).unwrap();
    let Some(PortDrive::Torque { torque: on_shaft, .. }) = c.net.drive(c.pump) else { panic!("a pump loads a shaft") };
    c.net.commit();
    let at_speed = on_shaft.value();
    assert!(at_speed < 0.0, "the pump brakes its shaft");
}
