//! LOD-10 (`lod-networks.md` §8): a held hydraulic boom with a leaking seal round LOD0 → LOD2 → LOD0, against its twin
//! kept at LOD0, the oil counted in every store.

use kn_net_core::{Domain, Handle, Network, PortMotion};
use kn_net_fluid::{
    Accumulator, Counterbalance, Cylinder, DirectionalValve, HYDRAULIC_OIL, Hose, Orifice, Pump, Relief, Tank, Volume,
};
use kn_units::{
    CubicMeters, CubicMetersPerRadian, CubicMetersPerSecond, Meters, MetersPerSecond, Pascals, Radians,
    RadiansPerSecond, Seconds, SquareMeters,
};

use crate::Ward;

const DT: Seconds = Seconds::new(1.0 / 240.0);

/// The boom's circuit and its stores.
struct Boom {
    net: Network<f64>,
    valve: Handle<DirectionalValve>,
    tank: Handle<Tank>,
    accumulator: Handle<Accumulator>,
    cylinder: Handle<Cylinder>,
    volumes: Vec<Handle<Volume>>,
    /// Everything but the stores and the pump, the elements a Ward equivalent stands in for.
    far: Vec<usize>,
}

/// A 10 cc/rev pump at 1,500 rpm with a 140 bar relief feeds a tandem-centre valve (20 mm² a path); its A line runs
/// through a counterbalance valve (150 bar, 3:1 pilot from the B line) to a 50/28 mm boom cylinder's cap end, held at
/// half stroke, with a 4 L accumulator (80 bar precharge) on it; a worn seal leaks the cap end to the tank through
/// 0.0305 mm² (0.2 L/min at 140 bar by the orifice law); the counterbalance valve is set above the relief, so it
/// holds.
fn boom() -> Boom {
    let oil = HYDRAULIC_OIL;
    let mut net = Network::<f64>::default();
    let [tank, inlet, p, t, a, b, cap, rod] = [(); 8].map(|()| net.node(Domain::Hydraulic));
    let tank_at = net.add(Tank::new(tank, SquareMeters::new(0.25), CubicMeters::new(0.1), CubicMeters::new(0.05), oil));
    let mut far = vec![net.add(Hose::new(tank, inlet, Meters::new(0.025), Meters::new(0.5), oil)).index()];
    let d = CubicMetersPerRadian::from_cc_per_rev(10.0);
    let pump = net.add(Pump::new(inlet, p, d, 0.9, 0.0, Pascals::from_bar(150.0), 50.0 * core::f64::consts::PI));
    let rated = CubicMetersPerSecond::from_liters_per_minute(30.0);
    far.push(net.add(Relief::new(p, tank, Pascals::from_bar(140.0), rated)).index());
    let valve = net.add(DirectionalValve::new([p, t, a, b], SquareMeters::new(20e-6), oil));
    let check = CubicMetersPerSecond::from_liters_per_minute(60.0);
    let cbv = Counterbalance::new([a, cap, b], Pascals::from_bar(150.0), 3.0, SquareMeters::new(1e-4), check, oil);
    far.extend([
        valve.index(),
        net.add(cbv).index(),
        net.add(Hose::new(t, tank, Meters::new(0.012), Meters::new(1.0), oil)).index(),
        net.add(Hose::new(b, rod, Meters::new(0.01), Meters::new(2.0), oil)).index(),
    ]);
    far.push(net.add(Orifice::new(cap, tank, SquareMeters::new(3.046e-8), oil)).index());
    let hose = CubicMeters::new(core::f64::consts::PI * 0.01 * 0.01 / 4.0);
    let volumes = [p, a, b, rod].map(|n| net.add(Volume::new(n, hose, oil))).to_vec();
    let accumulator = net.add(Accumulator::new(cap, CubicMeters::new(4e-3), Pascals::from_bar(80.0)));
    let cylinder = net.add(Cylinder::new(cap, rod, Meters::new(0.05), Meters::new(0.028), Meters::new(0.5), oil));
    net.set_motion(
        pump,
        PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(50.0 * core::f64::consts::PI) },
    );
    net.set_motion(cylinder, PortMotion::Sliding { travel: Meters::new(0.25), rate: MetersPerSecond::new(0.0) });
    Boom { net, valve, tank: tank_at, accumulator, cylinder, volumes, far }
}

/// All the oil it holds: the tank's, the accumulator's, the cylinder's chambers' and what the hoses' oil is squeezed.
fn oil(b: &Boom) -> f64 {
    let n = &b.net;
    n.get(b.tank).unwrap().contents().value()
        + n.get(b.accumulator).unwrap().contents().value()
        + n.get(b.cylinder).unwrap().oil().value()
        + b.volumes.iter().map(|&v| n.get(v).unwrap().squeezed().value()).sum::<f64>()
}

/// The oil held on the boom's side of the counterbalance valve: the accumulator's and the cap end's.
fn held(b: &Boom) -> f64 {
    b.net.get(b.accumulator).unwrap().contents().value() + b.net.get(b.cylinder).unwrap().oil().value()
}

/// Sixty seconds: the valve thrown to A charges the accumulator to the relief's pressure for 8 s, then centres; the
/// boom is held at LOD0 to 15 s, at LOD2 (a Ward equivalent at 30 Hz, the stores and the pump kept) to 45 s, then at
/// LOD0 again. From the demotion on, the oil counted in every store drifts no more than the twin's own (its Newton
/// tolerance, under 1e-9 m³ over the 45 s), the oil leaked from the held side (by hand 0.2 L/min for 45 s, 0.15 L)
/// matches the twin's to 1 %, and the cap end's pressure on return is the twin's to 0.5 % (no relief slam).
#[test]
fn a_held_boom_round_the_tiers_keeps_its_oil() {
    let (mut car, mut twin) = (boom(), boom());
    let (centre, lod2, back) = (1_920u64, 3_600, 10_800);
    for v in [&mut car, &mut twin] {
        v.net.get_mut(v.valve).unwrap().command = 1.0;
    }
    let (mut start, mut twin_start, mut cap) = (0.0, 0.0, [0.0; 2]);
    let (mut ward, mut from, mut drift): (Option<Ward<f64>>, [f64; 2], [f64; 2]) = (None, [0.0; 2], [0.0; 2]);
    for tick in 1..=14_400u64 {
        if tick == centre + 1 {
            for v in [&mut car, &mut twin] {
                v.net.get_mut(v.valve).unwrap().command = 0.0;
            }
        }
        twin.net.step(DT).unwrap();
        if let Some(w) = ward.as_mut() {
            w.tick(&mut car.net, tick, DT).unwrap();
        } else {
            car.net.step(DT).unwrap();
        }
        if tick == lod2 {
            from = [held(&car), held(&twin)];
            (start, twin_start) = (oil(&car), oil(&twin));
            ward = Some(Ward::demote(&mut car.net, &car.far, (8, 5, tick), 0.02).unwrap());
        }
        if tick == back
            && let Some(w) = ward.take()
        {
            assert!(w.taken() >= 1);
            w.promote(&mut car.net, tick, DT).unwrap();
            cap = [&car, &twin].map(|v| v.net.get(v.cylinder).unwrap().pressures()[0].value());
        }
        if tick >= lod2 {
            drift = [drift[0].max((oil(&car) - start).abs()), drift[1].max((oil(&twin) - twin_start).abs())];
        }
    }
    let leaked = [from[0] - held(&car), from[1] - held(&twin)];
    println!("drift {drift:?} m³; leaked {:.4} L, twin {:.4} L; cap {cap:?} Pa", leaked[0] * 1e3, leaked[1] * 1e3);
    assert!(drift[0] <= drift[1].max(1e-10) && drift[1] < 1e-9, "oil drift {drift:?} m³");
    assert!((leaked[0] - leaked[1]).abs() <= 0.01 * leaked[1] && (leaked[1] - 1.5e-4).abs() < 0.1 * 1.5e-4);
    assert!((cap[0] - cap[1]).abs() <= 0.005 * cap[1] && cap[1] > 100e5, "cap end {cap:?} Pa");
}
