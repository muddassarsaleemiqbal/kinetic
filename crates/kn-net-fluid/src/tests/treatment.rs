//! An air line's filter, regulator and lubricator.

use kn_net_core::{Domain, Handle, Network, Node};
use kn_units::{Kelvin, Pascals};

use super::actuate::{DT, charged, run, slopes_hold, sonic};
use crate::{ATMOSPHERE, REFERENCE_DENSITY, Treatment, TreatmentSpec, Valve, condensate, mixing_ratio, saturation};

const BAR: f64 = 1e5;

/// One of `spec` set to 6.3 bar on a line held at 7.3, with a tool of conductance `takes` on it: its outlet, bar, and what it passes, L/min free.
fn feeds(spec: TreatmentSpec, takes: f64) -> (f64, f64, Network<f64>, Handle<Treatment>) {
    let mut net = Network::<f64>::default();
    let [line, hose] = [(); 2].map(|()| net.node(Domain::Pneumatic));
    net.add(charged(line, 1e4, 7.3));
    net.add(charged(hose, 1.0, 0.0));
    let t = net.add(Treatment::new(line, hose, spec, Pascals::from_bar(6.3)));
    net.add(Valve::new(hose, Node::REFERENCE, sonic(takes.max(1e-15)), 0.35));
    run(&mut net, 20.0);
    let flow = net.get(t).unwrap().passes().0.value() / REFERENCE_DENSITY.value();
    (net.potential(hose) / BAR, 6e4 * flow, net, t)
}

/// Its flows' slopes, passing in its poppet's band and wide open, and venting.
#[test]
fn its_slopes_are_its_flows() {
    let n = Node::REFERENCE;
    let t = Treatment::new(n, n, TreatmentSpec::HALF, Pascals::from_bar(6.3));
    slopes_hold(
        "a treatment unit",
        &t,
        &[[7.3e5, 5.8e5, 0.0], [7.3e5, 3e5, 0.0], [7.3e5, 6.6e5, 0.0], [2e5, 1.5e5, 0.0], [6e5, 7.9e5, 0.0]],
    );
}

/// With nothing taken it holds what it was set to; it gives less the more is taken, the makers' 800 L/min and 4,000 at a bar less; and a tool that
/// takes 1,700 has 5.8 bar off the large one and 2.8 off the small. Turned down it lets its hose down to its new setting.
#[test]
fn a_regulator_droops() {
    for spec in [TreatmentSpec::QUARTER, TreatmentSpec::HALF] {
        assert!((feeds(spec, 0.0).0 - 6.3).abs() < 0.05);
    }
    let (small, flow, ..) = feeds(TreatmentSpec::QUARTER, 2.1e-8);
    let (large, more, ..) = feeds(TreatmentSpec::HALF, 1.05e-7);
    println!("{flow:.0} L/min at {small:.2} bar, {more:.0} at {large:.2}");
    assert!((small - 5.3).abs() < 0.3 && (700.0..950.0).contains(&flow));
    assert!((large - 5.3).abs() < 0.3 && (3_500.0..4_800.0).contains(&more));
    let (starved, ..) = feeds(TreatmentSpec::QUARTER, 5e-8);
    let (fed, _, mut net, t) = feeds(TreatmentSpec::HALF, 5e-8);
    println!("a wrench has {starved:.1} bar behind the small one, {fed:.1} behind the large");
    assert!(starved < 3.7 && fed > 5.7);
    net.get_mut(t).unwrap().set(Pascals::from_bar(3.0));
    run(&mut net, 5.0);
    let hose = net.get(t).unwrap().setting();
    assert!((hose.value() - 3e5).abs() < 1.0);
}

/// Damp air at 20 °C and 80 %, squeezed to 8.3 bar and cooled again, drops some 10 g of water a kilogram. The bowl takes 95 % until it is full, and then
/// all of it goes on. Freezing it first stops the unit, and will not drain.
#[test]
fn its_bowl_fills_passes_and_freezes() {
    let warm = Kelvin::from_celsius(20.0).unwrap();
    let outside = mixing_ratio(Pascals::new(0.8 * saturation(warm).value()), ATMOSPHERE);
    let wet = condensate(outside, Pascals::from_bar(8.3), warm).value();
    println!("{:.1} g a kilogram", 1e3 * wet);
    assert!((0.0095..0.0105).contains(&wet));
    let (_, _, mut net, t) = feeds(TreatmentSpec::QUARTER, 2.1e-8);
    net.get_mut(t).unwrap().brings(wet, warm);
    run(&mut net, 60.0);
    let r = net.get(t).unwrap();
    let (water, oil) = r.bowls();
    let came = r.passes().0.value() * wet * 60.0;
    assert!((water * 25e-3 / (0.95 * came) - 1.0).abs() < 0.03 && oil < 1.0 && r.passes().2);
    let before = r.passes().0.value();
    net.get_mut(t).unwrap().brings(wet, Kelvin::from_celsius(-5.0).unwrap());
    run(&mut net, 10.0);
    let iced = net.get_mut(t).unwrap();
    assert!(iced.iced() && !iced.drain() && iced.passes().0.value() < 0.4 * before);
    iced.brings(wet, warm);
    run(&mut net, 400.0);
    let r = net.get_mut(t).unwrap();
    assert!(r.bowls().0 > 0.999 && (r.passes().1.value() / (r.passes().0.value() * wet) - 1.0).abs() < 1e-6);
    assert!(r.drain() && r.bowls().0 == 0.0);
    r.refit(None);
    run(&mut net, 10.0 * DT);
    assert_eq!(net.get(t).unwrap().passes().0.value(), 0.0);
}
