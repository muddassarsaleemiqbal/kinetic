//! The log splitter's oil circuit and the flange its pressure line is bolted on with.

use core::f64::consts::PI;

use super::*;

pub(super) type Parts = (
    [Handle<Pump>; 2],
    OilCare,
    [Node; 2],
    Handle<Unloader>,
    Handle<SectionalValve>,
    Handle<Cylinder>,
    Handle<Hose>,
    FlangeLeak,
);

/// The oil's circuit, its tank the reference.
pub(super) fn circuit() -> (Network<f64>, Parts) {
    let mut oil = Network::<f64>::default();
    let t = Node::REFERENCE;
    let [large, line, feed, cap, rod, suction, back] = [(); 7].map(|()| oil.node(Domain::Hydraulic));
    for (n, litres) in [(large, 0.2), (line, 0.5), (feed, 0.15), (cap, 0.3), (rod, 0.3), (suction, 0.3), (back, 0.3)] {
        oil.add(Volume::new(n, CubicMeters::new(1e-3 * litres), OIL));
    }
    let mut pump = |to: Node, lpm: f64| {
        let d = CubicMetersPerRadian::new(lpm * LPM / SPEED / 0.95);
        oil.add(Pump::new(suction, to, d, 0.9, 0.05, Pascals::from_bar(RELIEF), SPEED).drawing())
    };
    let pumps = [pump(large, GEARS[0]), pump(line, GEARS[1])];
    let rated = CubicMetersPerSecond::new((GEARS[0] + GEARS[1]) * LPM);
    oil.add(Check::new(large, line, Pascals::from_bar(0.3), rated));
    oil.add(Relief::new(line, back, Pascals::from_bar(RELIEF), rated));
    let mm2 = |a: f64| SquareMeters::new(1e-6 * a);
    let [opens, shuts] = UNLOADS.map(Pascals::from_bar);
    let unloader = oil.add(Unloader::new([large, back, line], opens, shuts, mm2(60.0), OIL));
    // Its working hose, 3/4 in and 1.2 m from the pump's line to the valve, rated to work at 100 bar.
    let hose = Hose::new(line, feed, Meters::new(BORE), Meters::new(1.2), OIL).rated(Pascals::from_bar(100.0), t);
    let hose = oil.add(hose);
    let flange = FlangeLeak::new(&mut oil, bolted(), mm2(0.25 * PI * 1e6 * BORE * BORE), line, OIL);
    let valve = oil.add(SectionalValve::new([feed, back, feed, back, cap, rod], mm2(PORTS.0), mm2(90.0), OIL));
    let [bore, d, stroke] = RAM.map(Meters::new);
    let ram = oil.add(Cylinder::new(cap, rod, bore, d, stroke, OIL));
    // A spin-on element of its class: β10 = 200, 12 g to 3.5 bar, 0.35 bar clean.
    let element = Filter::new(
        200.0,
        Kilograms::new(0.012),
        (Pascals::from_bar(0.35), Pascals::from_bar(3.5)),
        (rated, PascalSeconds::new(0.04)),
        Some(Pascals::from_bar(1.7)),
    );
    let mut care = OilCare::new(&mut oil, [t, suction, back], element, (CubicMeters::new(OILED), Dirt::CLEAN));
    for (pump, lpm) in pumps.into_iter().zip(GEARS) {
        care.watch(pump, CubicMeters::new(lpm * LPM / SPEED / 0.95 * 2.0 * PI));
    }
    (oil, (pumps, care, [large, line], unloader, valve, ram, hose, flange))
}

/// The flange of its pressure line on the pump: four M10 of class 8.8 on a fibre gasket 30 mm across and 3 mm wide in effect. By ASME's
/// Appendix 2 it wants 25 kN of its bolts together to be tight at 200 bar, a quarter of what they are tightened to.
fn bolted() -> Flange {
    let area = SquareMeters::new(58e-6);
    let bolt = Bolt {
        pitch: Meters::new(1.5e-3),
        pitch_diameter: Meters::new(9.026e-3),
        stress_area: area,
        head_radius: Meters::new(6.6e-3),
        thread_friction: 0.14,
        head_friction: 0.14,
        ultimate: Pascals::new(800e6),
        shear_factor: 0.6,
    };
    Flange {
        clamp: Clamp { bolt, preload: Newtons::new(TIGHT), faying_friction: 0.2, surfaces: 1 },
        bolts: 4,
        load_factor: 0.2,
        stretch: NewtonsPerMeter::new(210e9 * area.value() / 0.025),
        gasket: (Meters::new(0.030), Meters::new(0.003)),
        factor: 2.0,
    }
}
