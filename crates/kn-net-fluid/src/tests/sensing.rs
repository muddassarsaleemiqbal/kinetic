//! A load-sensing bank against its own promises (Manring, *Hydraulic Control Systems*, 2005, sections 5.3 and 7.5): a
//! section's flow goes by its spool alone, the pump stands its margin over the load, and no more is asked of its shaft
//! than its limiter allows.

use kn_net_core::{Domain, Handle, Network, Node, PortMotion};
use kn_units::{
    CubicMeters, CubicMetersPerRadian, CubicMetersPerSecond, NewtonMeters, Pascals, Radians, RadiansPerSecond, Seconds,
    SquareMeters,
};

use super::close;
use crate::{Compensator, HYDRAULIC_OIL, Relief, SectionalValve, Sensing, SensingPump, Volume};

/// The compensator's drop across its spool and the pump's margin over the load, Pa; the pump's speed, rad/s, its
/// displacement, m³/rad, and its efficiency.
const DROP: f64 = 14e5;
const MARGIN: f64 = 25e5;
const SPEED: f64 = 200.0;
const D: f64 = 224e-6 / core::f64::consts::TAU;
const ETA: f64 = 0.9;

struct Bank {
    net: Network<f64>,
    pump: Handle<SensingPump>,
    spool: Handle<SectionalValve>,
}

/// One section of the bank driving a load that holds its line at `load` Pa, its spool commanded to `s`, two seconds on.
fn bank(load: f64, s: f64, limit: f64) -> Bank {
    let mut net = Network::<f64>::default();
    let t = Node::REFERENCE;
    let [gallery, p, a] = [(); 3].map(|()| net.node(Domain::Hydraulic));
    let sensing = Sensing { margin: Pascals::new(MARGIN), cut_off: Pascals::from_bar(343.0) };
    let pump = SensingPump::new([t, gallery, a], CubicMetersPerRadian::new(D), ETA, 0.0, SPEED, sensing);
    let pump = net.add(pump.limited(NewtonMeters::new(limit)));
    let area = SquareMeters::new(2e-4);
    net.add(Compensator::before([gallery, p, a], Pascals::new(DROP), SquareMeters::new(4e-4), HYDRAULIC_OIL));
    let spool = SectionalValve::new([t, t, p, t, a, t], area, SquareMeters::new(1e-9), HYDRAULIC_OIL).proportional();
    let spool = net.add(spool);
    // The load: a relief so wide that it passes any flow here within a bar of its cracking.
    net.add(Relief::new(a, t, Pascals::new(load), CubicMetersPerSecond::new(load / 1e5)));
    for node in [gallery, p, a] {
        net.add(Volume::new(node, CubicMeters::new(1e-3), HYDRAULIC_OIL));
    }
    net.get_mut(spool).unwrap().command = s;
    for _ in 0..480 {
        net.set_motion(pump, PortMotion::Turning { angle: Radians::new(0.0), rate: RadiansPerSecond::new(SPEED) });
        assert!(net.step(Seconds::new(1.0 / 240.0)).unwrap().converged);
    }
    Bank { net, pump, spool }
}

/// Half open, the section passes `Cd (a/2) √(2 Δp / ρ)` at its compensator's drop, whatever its load,
/// to the compensator's half bar in fourteen; and the pump stands 25 bar over the load, to its spool's 2 bar.
#[test]
fn a_sections_flow_goes_by_its_spool_and_not_its_load() {
    let want = 0.61 * 0.5 * 2e-4 * libm::sqrt(2.0 * DROP / HYDRAULIC_OIL.density.value());
    for load in [50e5, 120e5, 200e5] {
        let b = bank(load, 0.5, 1e4);
        let q = b.net.get(b.spool).unwrap().path_flows()[1].value();
        assert!(close(q, want, 0.02), "{q} m³/s at {load} Pa, {want} by its opening");
        let over = b.net.get(b.pump).unwrap().rise().value() - load;
        assert!((over - MARGIN).abs() < 2e5, "the pump stands {over} Pa over its load");
    }
}

/// Asked for more than the limiter lets it take, the pump gives `T η ω / Δp`: its flow falls as its pressure rises, and
/// its shaft's torque stays the limiter's.
#[test]
fn a_limited_pump_trades_flow_for_pressure() {
    let torque = 200.0;
    for load in [120e5, 200e5, 280e5] {
        let b = bank(load, 1.0, torque);
        let pump = b.net.get(b.pump).unwrap();
        assert!(close(pump.torque().value(), torque, 1e-3), "{} N m at {load} Pa", pump.torque().value());
        let want = torque * ETA * SPEED / pump.rise().value();
        assert!(close(pump.flow().value(), want, 1e-3), "{} m³/s, {want} by its power", pump.flow().value());
    }
}
