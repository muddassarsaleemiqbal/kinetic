//! WR-05 in the network: a weeping crimp drains its line through the orifice law, and a fatigued hose bursts at its
//! residual pressure and drops the line.

use kn_net_core::{Domain, Network, Settings};
use kn_net_fluid::HYDRAULIC_OIL;
use kn_units::{Kelvin, Pascals, Seconds, SquareMeters};
use kn_wear::Hose;

use super::{Source, close};
use crate::Leak;

const STEP: Seconds = Seconds::new(1.0 / 240.0);

fn dn12() -> Hose {
    Hose::braided(Pascals::new(275e5), SquareMeters::new(core::f64::consts::PI * 0.006 * 0.006))
}

/// (a) A crimp aged to its weep (0.05 mm²) on a line held at 150 bar leaks C_d A √(2Δp/ρ) = 0.61 × 0.05 mm² ×
/// √(2 × 150 bar / 870 kg/m³) = 5.664 mL/s of ISO VG 46 oil, within 0.5 % (Merritt, *Hydraulic Control Systems*,
/// section 3.2); the same hose sound leaks nothing.
#[test]
fn wr_05_a_weeping_crimp_drains_its_line_by_the_orifice_law() {
    for (aged, expected) in [(false, 0.0), (true, 5.663_7e-6)] {
        let mut net = Network::<f64>::new(Settings::default());
        let line = net.node(Domain::Hydraulic);
        net.add(Source::held(line, 150e5, 1e-6));
        let mut hose = dn12();
        if aged {
            hose.heat(Seconds::new(1e12), Kelvin::STANDARD_AMBIENT);
        }
        let mut leak = Leak::new(&mut net, hose, line, HYDRAULIC_OIL);
        for _ in 0..10 {
            net.step(STEP).ok();
            leak.sample(&mut net, STEP, Kelvin::STANDARD_AMBIENT);
        }
        let flow = leak.flow(&net).value();
        if aged {
            assert!(close(flow, expected, 5e-3), "weep {flow} m³/s");
        } else {
            assert!(flow.abs() < 1e-12, "sound hose leaks {flow}");
        }
    }
}

/// (b) A hose with half its 200,000 impulses spent bursts at 2.5 × 275 = 687.5 bar. Its line is raised a bar a step
/// from 600 bar behind a pump's 10⁻¹⁰ m³/(s·Pa): it bursts within 1 % of that, its hole is half the bore, and the line
/// falls at once from 688 bar to where the pump's flow, 10⁻¹⁰ (688 bar − p), matches the hole's C_d A √(2p/ρ):
/// 118.5 bar, within 1 %.
#[test]
fn wr_05_a_fatigued_hose_bursts_at_its_residual_pressure_and_drops_the_line() {
    let mut net = Network::<f64>::new(Settings::default());
    let line = net.node(Domain::Hydraulic);
    let pump = net.add(Source::held(line, 600e5, 1e-10));
    let mut hose = dn12();
    for _ in 0..100_000 {
        hose.pressure(Pascals::new(1.33 * 275e5));
    }
    let mut leak = Leak::new(&mut net, hose, line, HYDRAULIC_OIL);
    let mut burst_at = None;
    for bar in 600..800 {
        if let Some(source) = net.get_mut(pump) {
            source.target = f64::from(bar) * 1e5;
        }
        net.step(STEP).ok();
        if leak.sample(&mut net, STEP, Kelvin::STANDARD_AMBIENT) {
            burst_at = Some(net.potential(line));
            break;
        }
    }
    let burst_at = burst_at.unwrap_or(0.0);
    assert!(close(burst_at, 687.5e5, 1e-2), "burst at {burst_at} Pa");
    assert!(close(leak.hose.leak().value(), 0.5 * core::f64::consts::PI * 0.006 * 0.006, 1e-12));
    net.step(STEP).ok();
    let after = net.potential(line);
    assert!(close(after, 118.54e5, 1e-2), "line after the burst {after} Pa");
}
