use kn_net_core::{Domain, Network, Node, Settings};
use kn_net_fluid::HYDRAULIC_OIL;
use kn_units::{Pascals, Radians, Seconds};

use super::Source;
use crate::{CentreJoint, CentreJointSpec};

/// A joint of two passages, 200 bar in the upper and none in the lower. Sound, nothing passes. Turned until the clean seals'
/// squeeze is worn through by hand, `r θ k (p + p₀) = squeeze`, the oil goes by at the narrow gap's `π d h³ Δp / 12 μ L`;
/// and the save holds what is worn.
#[test]
fn oil_passes_a_seal_worn_through_its_squeeze_at_a_narrow_gaps_flow() {
    let spec = CentreJointSpec { sand: 1.0, ..CentreJointSpec::DIGGER };
    let mut net = Network::<f64>::new(Settings::default());
    let [upper, lower] = [0; 2].map(|_| net.node(Domain::Hydraulic));
    let drop = Pascals::from_bar(200.0);
    net.add(Source::held(upper, drop.value(), 1e-3));
    net.add(Source::held(lower, 0.0, 1e-3));
    let mut joint = CentreJoint::new(&mut net, &[upper, lower], Node::REFERENCE, &spec, HYDRAULIC_OIL);
    let step = |net: &mut Network<f64>, joint: &CentreJoint| {
        net.step(Seconds::new(1e-4)).unwrap();
        joint.flows(net)[1].value()
    };
    let whole = spec.seal.squeeze.value()
        / (0.5 * spec.seal.diameter.value() * spec.seal.wear * (drop.value() + spec.seal.preload.value()));
    joint.work(&mut net, Radians::new(0.99 * whole), drop);
    assert_eq!(step(&mut net, &joint), 0.0);
    joint.work(&mut net, Radians::new(0.02 * whole + 0.2 * whole), drop);
    let c = spec.clearance.value();
    let by = core::f64::consts::PI * spec.seal.diameter.value() * c.powi(3) * drop.value()
        / (12.0 * HYDRAULIC_OIL.viscosity.value() * spec.land.value());
    let flow = step(&mut net, &joint);
    assert!((flow / by - 1.0).abs() < 0.01, "{} L/min, {} by hand", flow * 6e4, by * 6e4);
    joint.renew(&mut net);
    assert_eq!(step(&mut net, &joint), 0.0);
}
