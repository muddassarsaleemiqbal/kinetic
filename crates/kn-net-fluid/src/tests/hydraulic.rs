//! Hydraulics: a pump, relief valve, directional valve and cylinder.

use kn_units::{
    CubicMeters, CubicMetersPerRadian, CubicMetersPerSecond, Meters, Pascals, Radians, RadiansPerSecond, Seconds,
    SquareMeters,
};

use super::close;
use crate::{Accumulator, Cylinder, DirectionalValve, HYDRAULIC_OIL, Hose, Orifice, Pump, Relief, Tank, Volume};
use kn_net_core::{Domain, Handle, Network, PortDrive, PortMotion};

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
    /// The tank's port and the pump's inlet, the two ends of the suction hose.
    pub(super) suction: (kn_net_core::Node, kn_net_core::Node),
    pub(super) tank: Handle<Tank>,
    /// The hoses' oil, at their ends.
    pub(super) volumes: Vec<Handle<Volume>>,
}

/// A 10 cc/rev pump (η_hm = 0.9, no slip) at 1,500 rpm draws from a tank through a suction hose; a relief valve
/// cracks at 150 bar and passes 30 L/min at 165 bar; a 4/3 tandem-centre valve (20 mm² a path) feeds a
/// 50/28 × 500 mm cylinder through 2 m hoses of 10 mm bore.
pub(super) fn circuit() -> Circuit {
    circuit_with(kn_net_core::Settings::default())
}

/// [`circuit`] with its network's settings.
pub(super) fn circuit_with(settings: kn_net_core::Settings) -> Circuit {
    let oil = HYDRAULIC_OIL;
    let mut net = Network::<f64>::new(settings);
    let mut node = || net.node(Domain::Hydraulic);
    let (tank, inlet, p, t, a, b, ca, cb) = (node(), node(), node(), node(), node(), node(), node(), node());
    let tank_at = net.add(Tank::new(tank, SquareMeters::new(0.25), CubicMeters::new(0.1), CubicMeters::new(0.05), oil));
    net.add(Hose::new(tank, inlet, Meters::new(0.025), Meters::new(0.5), oil));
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
    let volumes = [p, a, b, ca, cb].map(|n| net.add(Volume::new(n, hose, oil))).to_vec();
    let cyl = Cylinder::new(ca, cb, Meters::new(0.05), Meters::new(0.028), Meters::new(0.5), oil);
    let cylinder = net.add(cyl);
    net.set_motion(pump, PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(SPEED) });
    Circuit { net, pump, valve, relief, cylinder, suction: (tank, inlet), tank: tank_at, volumes }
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

/// The valve thrown to A: the rod extends at `Q / (A (1 + p/β))` = 2.5e-4 / (1.9635e-3 × 1.0052) = 0.1267 m/s
/// against 10 kN (51 bar at the piston, 52 bar in the cap end; the oil filling it is squeezed by `p/β` = 0.52 %);
/// the closed lands' leakage at that pressure takes 1.1 % by hand. At the end stop the relief valve holds its
/// pressure line, `150 bar + 15 L/min ÷ (30 L/min / 15 bar)` = 157.5 bar, and the pump takes
/// `T = D p / (2π η_hm)` = 10 cc × 157.5 bar / (2π × 0.9) = 27.85 N·m from its shaft. Tolerances 2 % on the speed
/// (the leakage), 1 % on the pressure and torque, and 4 % on the relief's flow (the closed lands leak 0.4 L/min
/// at 157 bar, by the orifice law).
///
/// The pump draws its whole 15 L/min through the 25 mm × 0.5 m suction hose: `Re` = 4ρQ/(πμd) = 426, laminar, so
/// Hagen-Poiseuille's `128 μ L Q / (π d⁴)` = 128 × 0.026 × 0.5 × 2.5e-4 / (π × 0.025⁴) = 339 Pa is lost between the
/// tank and the inlet, far from cavitation (issue #51: the bore was 0.5 m, a typo). Tolerance 2 %.
#[test]
fn a_cylinder_extends_at_q_over_a_and_the_relief_holds_at_the_stop() {
    let mut c = circuit();
    c.net.get_mut(c.valve).unwrap().command = 1.0;
    let mut state = (0.0, 0.0);
    for _ in 0..360 {
        state = step(&mut c, 200.0, 10_000.0, state, 0.5);
    }
    assert!(close(state.0, 0.126_66, 0.02), "extending at {} m/s", state.0);
    let (tank, inlet) = c.suction;
    let lost = c.net.potential(tank) - c.net.potential(inlet);
    assert!(close(lost, 339.0, 0.02), "the suction hose loses {lost} Pa");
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

/// A cylinder's cap end is drawn out at 0.1 m/s while a 0.5 mm² orifice from the tank can feed it only
/// 0.3 L/min of the 11.8 L/min it needs. Oil cannot hold tension: the cap end must bottom out just above a perfect
/// vacuum, −1.013 25 bar gauge (ISO 2533's sea-level atmosphere), and never below it (Merritt, section 2.3).
#[test]
fn a_starved_chamber_bottoms_out_above_vacuum() {
    let oil = HYDRAULIC_OIL;
    let mut net = Network::<f64>::default();
    let (tank, cap, rod) = (net.node(Domain::Hydraulic), net.node(Domain::Hydraulic), net.node(Domain::Hydraulic));
    net.add(Tank::new(tank, SquareMeters::new(0.25), CubicMeters::new(0.1), CubicMeters::new(0.05), oil));
    net.add(crate::Orifice::new(tank, cap, SquareMeters::new(0.5e-6), oil));
    net.add(Hose::new(rod, tank, Meters::new(0.01), Meters::new(1.0), oil));
    let cyl = net.add(Cylinder::new(cap, rod, Meters::new(0.05), Meters::new(0.028), Meters::new(0.5), oil));
    let (mut x, v, mut lowest) = (0.0, 0.1, 0.0_f64);
    for _ in 0..480 {
        let motion = |x| PortMotion::Sliding { travel: Meters::new(x), rate: kn_units::MetersPerSecond::new(v) };
        net.set_motion(cyl, motion(x));
        net.solve(DT).unwrap();
        x += v * DT.value();
        net.set_motion(cyl, motion(x));
        net.commit();
        lowest = lowest.min(net.get(cyl).unwrap().pressures()[0].value());
    }
    assert!(lowest > -101_325.0, "the cap end fell to {lowest} Pa, below a vacuum");
    assert!(lowest < -95_000.0, "the starved cap end only fell to {lowest} Pa");
}

/// A sealed cylinder whose rod is worked back and forth makes no oil: each chamber cavitates on its out-stroke and
/// the cavity collapses on its in-stroke, so after whole cycles both pressures are what they were (conservation of
/// mass; Wylie & Streeter, section 8.6). Rod at 200 mm ± 10 mm, 8 Hz, 20 cycles. The rate form this replaced went
/// from 3.1 to 66.9 bar in the cap end over 19 cycles (issue #13).
#[test]
fn a_sealed_cylinder_worked_back_and_forth_makes_no_oil() {
    let oil = HYDRAULIC_OIL;
    let mut net = Network::<f64>::default();
    let (cap, rod) = (net.node(Domain::Hydraulic), net.node(Domain::Hydraulic));
    let cyl = net.add(Cylinder::new(cap, rod, Meters::new(0.05), Meters::new(0.028), Meters::new(0.5), oil));
    let w = 2.0 * core::f64::consts::PI * 8.0;
    let at = |n: u32| 0.2 + 0.01 * libm::sin(w * f64::from(n) * DT.value());
    let motion = |x, v| PortMotion::Sliding { travel: Meters::new(x), rate: kn_units::MetersPerSecond::new(v) };
    let (steps_per_cycle, mut after, mut highest) = (30_u32, Vec::new(), 0.0_f64);
    for n in 0..steps_per_cycle * 20 {
        let (x0, x1) = (at(n), at(n + 1));
        let rate = (x1 - x0) / DT.value();
        net.set_motion(cyl, motion(x0, rate));
        net.solve(DT).unwrap();
        net.set_motion(cyl, motion(x1, rate));
        net.commit();
        let p = net.get(cyl).unwrap().pressures().map(|p| p.value());
        highest = highest.max(p[0]);
        if (n + 1) % steps_per_cycle == 0 {
            after.push(p);
        }
    }
    let (first, last) = (after.first().copied().unwrap(), after.last().copied().unwrap());
    for k in 0..2 {
        assert!(
            (last[k] - first[k]).abs() < 1e4,
            "chamber {k} went from {} to {} Pa over 19 cycles",
            first[k],
            last[k]
        );
    }
    // By hand, from where the cavity closes at 200 mm to 190 mm: β A Δx / V = 1 GPa × 19.6 cm³ / (19.6 cm² × 190 mm
    // + 69 cm³ dead) = 444 bar, the chamber stiffening as it shrinks (440 bar with the volume at 195 mm).
    assert!(highest > 4.2e7 && highest < 4.7e7, "the cap end peaked at {highest} Pa");
}

/// A node fed from a held pressure through a conductance: a line from a pump, or a starving draw.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct Feed {
    node: [kn_net_core::Node; 1],
    pressure: f64,
    conductance: f64,
}

impl kn_net_core::Element<f64> for Feed {
    fn terminals(&self) -> &[kn_net_core::Node] {
        &self.node
    }

    fn eval(&self, _: &kn_net_core::Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        flows[0] = self.conductance * (v[0] - self.pressure);
        jac[0] = self.conductance;
    }
}

/// A 0.1 L hose volume drawn into cavitation (about 2 mL drawn out at the floor, −96 kPa), then fed: in one step the
/// cavity collapses and the oil is pressed toward the feed's pressure (Wylie & Streeter, section 8.6). Each step's
/// solve converges in a few Newton iterations, at most 8, for feeds from 1e-13 to 1e-9 m³/(s·Pa) and pressures from
/// −93 kPa to 100 bar (core stress gate, round 8, where a trapped line's slow climb out of its cavity was suspected
/// and ruled out; the round 8 review: the test once ran one feed and one pressure).
#[test]
fn a_collapsing_cavity_converges_in_a_few_iterations() {
    for conductance in [1e-13, 1e-11, 1e-9] {
        for fed in [-93e3, 0.0, 100e5] {
            let mut net = Network::<f64>::default();
            let node = net.node(Domain::Hydraulic);
            net.add(Volume::new(node, CubicMeters::new(1e-4), HYDRAULIC_OIL));
            let feed = net.add(Feed { node: [node], pressure: -120e3, conductance: 1e-9 });
            let mut worst = 0;
            for k in 0..40 {
                if k == 20 {
                    let f = net.get_mut(feed).unwrap();
                    (f.pressure, f.conductance) = (fed, conductance);
                }
                let r = net.solve(DT).unwrap();
                assert!(r.converged, "{conductance} to {fed} Pa: step {k} did not converge: {r:?}");
                worst = worst.max(r.iterations);
                net.commit();
                if k == 19 {
                    let p = net.potential(node);
                    assert!(p < -90e3 && p > -101_325.0, "drawn to {p} Pa, not into a cavity above vacuum");
                }
            }
            if conductance == 1e-9 && fed == 100e5 {
                let p = net.potential(node);
                assert!(close(p, 100e5, 1e-3), "fed to {p} Pa");
            }
            assert!(worst <= 8, "{conductance} to {fed} Pa: a step took {worst} Newton iterations");
        }
    }
}

/// A step of no length, or of a length that is not finite, is refused, and the commit after it advances nothing: the
/// circuit then goes on bit for bit as one that never had it. Every state divides by the step; one of zero made the
/// cylinder's oil NaN for good (the determinism and safety audit, R3).
#[test]
fn a_step_of_no_length_is_refused_and_changes_nothing() {
    let mut a = circuit();
    let mut state = (0.0, 0.1);
    for _ in 0..10 {
        state = step(&mut a, 5.0, 100.0, state, 0.5);
    }
    let mut twin = (0.0, 0.1);
    let mut c = circuit();
    for _ in 0..10 {
        twin = step(&mut c, 5.0, 100.0, twin, 0.5);
    }
    for bad in [0.0, -DT.value(), f64::NAN, f64::INFINITY] {
        assert_eq!(c.net.solve(Seconds::new(bad)), Err(kn_net_core::SolveError::InvalidInput));
        c.net.commit();
    }
    for _ in 0..5 {
        state = step(&mut a, 5.0, 100.0, state, 0.5);
        twin = step(&mut c, 5.0, 100.0, twin, 0.5);
    }
    assert_eq!(state.0.to_bits(), twin.0.to_bits());
    let (mut sa, mut sc) = (String::new(), String::new());
    a.net.write_state(&mut sa).unwrap();
    c.net.write_state(&mut sc).unwrap();
    assert_eq!(sa, sc);
}

/// A flow pushed into a node: a line returning to the tank.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct Return {
    node: [kn_net_core::Node; 1],
    flow: f64,
}

impl kn_net_core::Element<f64> for Return {
    fn terminals(&self) -> &[kn_net_core::Node] {
        &self.node
    }

    fn eval(&self, _: &kn_net_core::Ctx, _: &[f64], flows: &mut [f64], _: &mut [f64]) {
        flows[0] = -self.flow;
    }
}

/// Two lines returning 2 and 3 L/s into two fittings of one tank are solved as two parts, each on its own (a shared
/// outlet joined them), and the tank's oil rises by exactly what the two fittings pass, 5 L/s: 5 L in 240 steps
/// (continuity; to the network's flow tolerance a step).
#[test]
fn a_tank_with_a_fitting_for_each_line_keeps_the_lines_apart_and_sums_their_flows() {
    let oil = HYDRAULIC_OIL;
    let mut net = Network::<f64>::default();
    let tank = net.add_store(0.5, 1.0);
    let (floor, capacity) = (SquareMeters::new(1.0), CubicMeters::new(1.0));
    for flow in [2e-3, 3e-3] {
        let node = net.node(Domain::Hydraulic);
        let port = Tank::port(node, tank, &net, floor, capacity, oil);
        net.add(port);
        net.add(Return { node: [node], flow });
    }
    for _ in 0..240 {
        assert!(net.step(DT).unwrap().converged);
    }
    assert_eq!(net.parts(), 2);
    let risen = net.store(tank) - 0.5;
    assert!((risen - 5e-3).abs() < 240.0 * DT.value() * 1e-9, "the tank rose {risen} m³");
}

/// The cylinder of [`circuit`] extending against 10 kN, as it meets its end: the step whose travel would end past
/// the stroke reads its drive line as the steps before did. The chambers' volumes were clamped at the stroke's ends,
/// so in that step the line's damping (`A² / (G + C / Δt)`) fell to zero and its effort at zero rate became the
/// whole effort, which a light rod then took alone: a crane's steering rod was thrown to 43 m/s and its linkage
/// projected through to its other assembly (scene A at 4.3 s). Its damping stays within 10 % of the step before's.
#[test]
fn a_cylinder_meeting_its_end_keeps_its_drive_lines_damping() {
    let mut c = circuit();
    c.net.get_mut(c.valve).unwrap().command = 1.0;
    let mut state = (0.0, 0.0);
    let mut last = None;
    while state.1 < 0.5 {
        let (v, x) = state;
        c.net.set_motion(
            c.cylinder,
            PortMotion::Sliding { travel: Meters::new(x), rate: kn_units::MetersPerSecond::new(v) },
        );
        c.net.solve(DT).unwrap();
        let Some(PortDrive::Force { damping, .. }) = c.net.drive(c.cylinder) else { panic!("a cylinder drives a rod") };
        if x + v * DT.value() > 0.5
            && let Some(before) = last
        {
            assert!(
                close(damping.value(), before, 0.1),
                "{} N·s/m at the end, {before} the step before",
                damping.value()
            );
        }
        last = Some(damping.value());
        c.net.commit();
        state = step(&mut c, 200.0, 10_000.0, state, 0.5);
    }
}

/// A strut hung in the air, its rod drawn out till its cap end's oil is near a vacuum, behind its damping orifice and an
/// accumulator that is empty and passes nothing: no flow, so the accumulator's side stands at the cylinder's pressure,
/// here 510 Pa above it as the rod moves. Newton's step across a turbulent orifice lands as far below, and there and back
/// a billionth nearer each time; the step was given up. It settles.
#[test]
fn an_orifice_onto_an_empty_accumulator_settles() {
    let mut net = Network::<f64>::default();
    let (cap, gas) = (net.node(Domain::Hydraulic), net.node(Domain::Hydraulic));
    net.add(Volume::new(cap, CubicMeters::new(1.9e-4), HYDRAULIC_OIL));
    net.add(Orifice::new(cap, gas, SquareMeters::new(1.4e-4), HYDRAULIC_OIL));
    net.add(Accumulator::new(gas, CubicMeters::new(5e-3), Pascals::from_bar(40.0)));
    for apart in [510.0, 47.0, -510.0, 5e4] {
        net.set_potential(cap, -9.0e4);
        net.step(Seconds::new(1.0 / 240.0)).unwrap();
        net.set_potential(gas, net.potential(cap) + apart);
        let r = net.step(Seconds::new(1.0 / 240.0)).unwrap();
        assert!(r.converged && r.substeps == 0, "from {apart} Pa apart: {r:?}");
        assert!((net.potential(gas) - net.potential(cap)).abs() < 1.0);
    }
}
