//! Air springs against figures not our own: Docquier's test case of a coach's spring and its tank, and a small spring's measured
//! stiffness.

use core::f64::consts::TAU;

use kn_net_core::{Domain, Network, Node, PortMotion};
use kn_units::{CubicMeters, Meters, MetersPerSecond, NewtonsPerMeter, Pascals, Seconds, SquareMeters};

use super::actuate::{AMBIENT, slopes_hold, sonic};
use super::close;
use crate::{AIR, ATMOSPHERE, AirSpring, BellowsSpec, DuplexCheck, Pipe, Receiver, Walls};

const BAR: f64 = 1e5;

/// The dynamic stiffness, N/m, and loss factor of a spring of `spec` at gauge pressure `bar` shaken by a millimetre at `hertz`, with
/// Docquier's tank and pipe beside it or not, its walls keeping its air's heat or taking it.
fn shaken(spec: BellowsSpec, bar: f64, hertz: f64, tank: bool, walls: Walls) -> (f64, f64) {
    let mut net = Network::<f64>::default();
    let node = net.node(Domain::Pneumatic);
    let spring = AirSpring::new(node, spec, AIR, walls, AMBIENT).charged(Pascals::from_bar(bar));
    let spring = net.add(spring);
    net.set_potential(node, bar * BAR);
    if tank {
        let far = net.node(Domain::Pneumatic);
        let air = Receiver::new(far, CubicMeters::new(0.027), AIR, walls, AMBIENT).charged(Pascals::from_bar(bar));
        net.add(air);
        net.add(Pipe::new(node, far, (Meters::new(0.018), Meters::new(1.0)), AIR, AMBIENT));
        net.set_potential(far, bar * BAR);
    }
    let round = 400_u32;
    let dt = 1.0 / (hertz * f64::from(round));
    let (h0, omega, swing) = (spec.height.value(), TAU * hertz, 1e-3);
    let at = |k: u32| omega * dt * f64::from(k);
    let (mut with, mut against) = (0.0, 0.0);
    for k in 0..6 * round {
        let [here, next] = [k, k + 1].map(|k| h0 + swing * libm::sin(at(k)));
        let rate = MetersPerSecond::new((next - here) / dt);
        net.set_motion(spring, PortMotion::Sliding { travel: Meters::new(here), rate });
        net.solve(Seconds::new(dt)).unwrap();
        net.set_motion(spring, PortMotion::Sliding { travel: Meters::new(next), rate });
        net.commit();
        if k >= 5 * round {
            let push = net.get(spring).unwrap().force().value();
            with -= push * libm::sin(at(k + 1));
            against -= push * libm::cos(at(k + 1));
        }
    }
    let scale = 2.0 / (f64::from(round) * swing);
    (libm::hypot(with, against) * scale, against / with)
}

/// Docquier, *Multiphysics Modelling of Multibody Systems: Application to Railway Pneumatic Suspensions* (Louvain, 2010), tables 2.1
/// and 2.2 and figure 2.6: at 4 bar absolute the spring alone is 816 kN/m stiff keeping its heat and 583 losing it, with its tank
/// 245 and 175; as it is shaken faster the pipe's air is first carried along, and the spring is softer than at rest near 1.75 Hz,
/// then loses the tank, and near 14 Hz is stiffer than with none.
#[test]
fn a_coachs_spring_is_as_stiff_as_docquiers() {
    let bar = 4.0 - ATMOSPHERE.value() / BAR;
    let at = |hertz: f64, tank: bool, walls: Walls| shaken(BellowsSpec::COACH, bar, hertz, tank, walls);
    close(at(1.0, false, Walls::Insulated).0, 816e3, 0.01);
    close(at(1.0, false, Walls::Isothermal).0, 583e3, 0.01);
    close(at(0.1, true, Walls::Insulated).0, 245e3, 0.01);
    close(at(0.1, true, Walls::Isothermal).0, 175e3, 0.01);
    let sweep = [0.1, 1.75, 4.0, 8.0, 14.0, 20.0, 40.0].map(|hertz| (hertz, at(hertz, true, Walls::Insulated)));
    println!("{sweep:.2?}");
    let [still, slow, _, _, high, ..] = sweep.map(|s| s.1);
    assert!(slow.0 < still.0 && high.0 > 816e3, "{sweep:?}");
    assert!(sweep[2].1.1 > 0.2, "the pipe takes nothing out of it: {sweep:?}");
}

/// A spring of 0.5 L at 90 mm (Mendia-Garcia and others, *Journal of Sound and Vibration* 557, 2023, 117740, table 3 and the
/// forces beside it), its area and its taper from its maker's forces at 90 and 70 mm: its measured stiffness at 2 to 5 bar, taken
/// slowly over 5 mm either way, lies between ours losing its heat and ours keeping it, or within a tenth of that.
#[test]
fn a_small_springs_stiffness_is_the_measured_one() {
    // Bar, the maker's force at 90 mm and at 70, N, and the measured stiffness, N/mm.
    let rows = [
        (2.0, 1_000.0, 1_400.0, 43.0),
        (3.0, 1_500.0, 2_200.0, 62.4),
        (4.0, 2_060.0, 2_940.0, 77.7),
        (5.0, 2_620.0, 3_670.0, 94.2),
    ];
    for (bar, stands, pressed, measured) in rows {
        let area = stands / (bar * BAR);
        let spec = BellowsSpec {
            height: Meters::new(0.090),
            area: SquareMeters::new(area),
            taper: (pressed / stands - 1.0) / 0.020,
            volume: CubicMeters::new(0.5e-3),
            stop: (Meters::new(0.050), NewtonsPerMeter::new(1e6)),
        };
        let [slow, fast] = [Walls::Isothermal, Walls::Insulated].map(|w| shaken(spec, bar, 0.1, false, w).0 / 1e3);
        println!("{bar} bar: {slow:.1} to {fast:.1} N/mm, measured {measured}");
        assert!(measured > 0.9 * slow && measured < 1.1 * fast, "{bar} bar: {slow} to {fast} for {measured}");
    }
}

/// A curve that presses a bogie's one spring a bar more than the other leaves them so; past 1.47 bar the check between them lets the
/// fuller one down, either way round.
#[test]
fn a_duplex_check_keeps_a_curves_difference_and_not_a_bursts() {
    let check = DuplexCheck::new([Node::REFERENCE; 2], sonic(2e-8), Pascals::from_bar(1.47));
    slopes_hold("a duplex check", &check, &[[5e5, 4e5], [5e5, 3.4e5], [2e5, 3.6e5], [5e5, 1e5], [0.0, 4e5]]);
    let left = |bars: [f64; 2]| {
        let mut net = Network::<f64>::default();
        let nodes = bars.map(|bar| {
            let node = net.node(Domain::Pneumatic);
            let air = Receiver::new(node, CubicMeters::new(0.0386), AIR, Walls::Isothermal, AMBIENT);
            net.add(air.charged(Pascals::from_bar(bar)));
            net.set_potential(node, bar * BAR);
            node
        });
        net.add(DuplexCheck::new(nodes, sonic(2e-8), Pascals::from_bar(1.47)));
        for _ in 0..240 * 30 {
            net.step(Seconds::new(super::actuate::DT)).unwrap();
        }
        (net.potential(nodes[0]) - net.potential(nodes[1])) / BAR
    };
    close(left([4.5, 3.5]), 1.0, 1e-6);
    assert!((1.46..1.49).contains(&left([4.5, 0.5])), "{}", left([4.5, 0.5]));
    assert!((1.46..1.49).contains(&-left([0.5, 4.5])), "{}", left([0.5, 4.5]));
}
