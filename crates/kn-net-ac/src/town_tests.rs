//! A part large enough to be stamped from its last stamp, its flows summed and its matrix solved side by side: one
//! transformer's fifty-two streets, a fault put on one of them and taken off again.

use kn_math::Complex;
use kn_units::{Amps, Henries, Ohms, RadiansPerSecond, Seconds, VoltAmperes, Volts, Watts};

use crate::{Breaker, Fault, FaultKind, Line, Load, Source, Transformer};
use kn_net_core::{Domain, Handle, Network, Node, Settings};

const DT: Seconds = Seconds::new(1.0 / 240.0);
const OMEGA: f64 = 100.0 * core::f64::consts::PI;
const STREETS: usize = 52;
const BUSES: usize = 40;

fn nodes<const N: usize>(net: &mut Network<Complex>) -> [Node; N] {
    core::array::from_fn(|_| net.node(Domain::Electric))
}

/// The town, its breakers and a fault at each street's third bus.
fn town(settings: Settings) -> (Network<Complex>, Vec<Handle<Breaker>>, Vec<Handle<Fault>>) {
    let mut net = Network::new(settings);
    net.set_frequency(RadiansPerSecond::new(OMEGA));
    let [a, b, c] = nodes(&mut net);
    let star = [a, b, c, Node::REFERENCE];
    net.add(Source::balanced(star, Volts::new(5773.5), 0.0, Ohms::new(0.04), Henries::new(0.4 / OMEGA)));
    let [la, lb, lc] = nodes(&mut net);
    let windings = [a, b, c, la, lb, lc, Node::REFERENCE];
    let rating = VoltAmperes::new(2.5e6);
    net.add(Transformer::dyn11(windings, rating, Volts::new(10e3), Volts::new(400.0), 0.04, 0.011, OMEGA));
    let (mut breakers, mut faults) = (Vec::new(), Vec::new());
    for street in 0..STREETS {
        let [ha, hb, hc] = nodes(&mut net);
        let (rated, magnetic) = (Amps::new(250.0), Amps::new(1875.0));
        breakers.push(net.add(Breaker::moulded_case([la, lb, lc, ha, hb, hc], rated, magnetic)));
        let mut at = [ha, hb, hc, Node::REFERENCE];
        for bus in 0..BUSES {
            let next: [Node; 4] = nodes(&mut net);
            net.add(Line::new(&at, &next, Ohms::new(5.8e-3), Henries::new(2.4e-3 / OMEGA)));
            let watts = |k: usize| Watts::new(100.0 + f64::from(u32::try_from(street * 7 + bus * 3 + k).unwrap()));
            net.add(Load::star(next, [watts(0), watts(40), watts(90)], 0.9, Volts::new(231.0), OMEGA));
            if bus == 2 {
                faults.push(net.add(Fault::new(next)));
            }
            at = next;
        }
    }
    (net, breakers, faults)
}

/// Every stamp made from the last one, and every sum of flows found side by side, is a whole one's to the bit
/// (`Settings::check` counts any that is not), through a fault, the trip it causes and its clearing; and the network
/// solved so reads what one solved whole every step does.
#[test]
fn a_town_stamped_from_its_last_stamp_is_the_whole_stamp_bit_for_bit() {
    let run = |latency: bool| {
        let (mut net, breakers, faults) = town(Settings { latency, check: latency, ..Settings::default() });
        for step in 0..14 {
            if step == 4 || step == 7 {
                net.get_mut(faults[17]).unwrap().kind = if step == 4 { FaultKind::ThreePhase } else { FaultKind::None };
            }
            net.solve(DT).unwrap();
            assert!(net.report().converged, "step {step}");
            net.commit();
        }
        assert_eq!(net.latency_misses(), 0);
        let open: Vec<usize> = (0..STREETS).filter(|&i| !net.get(breakers[i]).unwrap().closed()).collect();
        assert_eq!(open, [17]);
        breakers.iter().map(|&b| net.get(b).unwrap().currents()[0].value()).collect::<Vec<_>>()
    };
    for (i, (made, whole)) in run(true).iter().zip(&run(false)).enumerate() {
        assert!((made - whole).abs() < 1e-7 * whole.max(1.0), "street {i}: {made} A against {whole}");
    }
}
