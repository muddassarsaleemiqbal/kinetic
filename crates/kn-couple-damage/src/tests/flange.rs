//! A pipe's flange in the network: it weeps under what bends the pipe, loses its bolts one by one past that, and parts.

use kn_net_core::{Domain, Network, Settings};
use kn_net_fluid::HYDRAULIC_OIL;
use kn_structure::{Bolt, Clamp, Flange, Pulls};
use kn_units::{Meters, NewtonMeters, Newtons, NewtonsPerMeter, Pascals, Seconds, SquareMeters};

use super::{Source, close};
use crate::FlangeLeak;

const STEP: Seconds = Seconds::new(1.0 / 240.0);

/// A DN 100 PN 16 flange on eight M16 of class 8.8, at 35 kN each, on a line held at 10 bar by a pump behind 10⁻⁷ m³/(s·Pa).
/// Straight it is dry. Bent by 12 kN·m it weeps by the orifice law. By 40 its worst bolt takes 145 kN against the 126 it breaks at;
/// the others follow a step apart, and with the last the line pours from its whole bore, down to the 1.4 bar at which that
/// passes what the pump gives.
#[test]
fn a_bent_pipes_flange_weeps_and_then_parts() {
    let bolt = Bolt {
        pitch: Meters::new(2e-3),
        pitch_diameter: Meters::new(14.701e-3),
        stress_area: SquareMeters::new(157e-6),
        head_radius: Meters::new(10.4e-3),
        thread_friction: 0.14,
        head_friction: 0.14,
        ultimate: Pascals::new(800e6),
        shear_factor: 0.6,
    };
    let flange = Flange {
        clamp: Clamp { bolt, preload: Newtons::new(35e3), faying_friction: 0.2, surfaces: 1 },
        bolts: 8,
        load_factor: 0.2,
        stretch: NewtonsPerMeter::new(210e9 * 157e-6 / 0.05),
        gasket: (Meters::new(0.138), Meters::new(0.012)),
        factor: 2.0,
    };
    let mut net = Network::<f64>::new(Settings::default());
    let line = net.node(Domain::Hydraulic);
    net.add(Source::held(line, 10e5, 1e-7));
    let bore = SquareMeters::new(7.85e-3);
    let mut leak = FlangeLeak::new(&mut net, flange, bore, line, HYDRAULIC_OIL);
    let mut run = |bending: f64, steps: u32| {
        let pulls = Pulls { bending: NewtonMeters::new(bending), ..Pulls::default() };
        let mut parted = None;
        for k in 0..steps {
            net.step(STEP).ok();
            if leak.sample(&mut net, &pulls) {
                parted = Some(k);
            }
        }
        (
            leak.flow(&net).value(),
            net.potential(line),
            parted,
            leak.flange.open(Pascals::new(net.potential(line)), &pulls),
        )
    };
    assert!(run(0.0, 10).0.abs() < 1e-12);
    let (weeps, p, parted, open) = run(12e3, 10);
    let by_law = 0.61 * open.value() * (2.0 * p / HYDRAULIC_OIL.density.value()).sqrt();
    assert!(parted.is_none() && weeps > 1e-6 && close(weeps, by_law, 1e-3), "{weeps} {by_law}");
    let (pours, p, parted, _) = run(40e3, 30);
    assert_eq!(parted, Some(7));
    assert!(close(p, 1.402e5, 1e-3) && close(pours, 1e-7 * (10e5 - p), 1e-6), "{pours} {p}");
}
