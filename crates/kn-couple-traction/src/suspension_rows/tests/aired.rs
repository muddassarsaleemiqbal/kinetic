use kn_net_core::{Domain, Network};
use kn_net_fluid::{AIR, AirSpring, BellowsSpec, LevellingValve, Pipe, Receiver, Walls};
use kn_units::{CubicMetersPerSecondPascal, Seconds};

use super::*;

/// The mass a coach's spring carries, kg.
const CARRIED: f64 = 8_000.0;

/// A coach's shock absorbers beside one of its springs, N·s/m, bolted through rubber: a sixth of critical.
const SHOCKS: f64 = 20_000.0;

/// `CARRIED` on a coach's spring with its tank, kept at 200 mm by its valve from 9 bar or not, going up at 0.1 m/s as it starts,
/// `more` kg put on it after a second, `damped` by that many N·s/m beside the spring: how high its spring stands every step for
/// `seconds`, at `steps` a second.
fn rides(kept: bool, (more, damped): (f64, f64), (seconds, steps): (u32, u32)) -> Vec<f64> {
    let spec = BellowsSpec::COACH;
    let mut net = Network::<f64>::default();
    let [main, bag, tank] = [(); 3].map(|()| net.node(Domain::Pneumatic));
    let bar = Pascals::new(CARRIED * G / spec.area.value());
    let air = |node, litres: f64, walls| Receiver::new(node, CubicMeters::new(litres * 1e-3), AIR, walls, cool());
    net.add(air(main, 1e4, Walls::Isothermal).charged(Pascals::from_bar(9.0)));
    net.add(air(tank, 27.0, Walls::Insulated).charged(bar));
    net.add(Pipe::new(bag, tank, (Meters::new(0.018), Meters::new(1.0)), AIR, cool()));
    let spring = net.add(AirSpring::new(bag, spec, AIR, Walls::Insulated, cool()).charged(bar));
    let valve = kept.then(|| {
        let passage = CubicMetersPerSecondPascal::new(1e-8);
        (net.add(LevellingValve::new([main, bag], passage, Meters::new(0.004), Meters::new(0.03))), spec.height)
    });
    for (node, bar) in [(main, Pascals::from_bar(9.0)), (bag, bar), (tank, bar)] {
        net.set_potential(node, bar.value());
    }
    let mut w = World::new(Settings { step: Seconds::new(1.0 / f64::from(steps)), ..Settings::default() });
    let dt = w.settings().step;
    let h = spec.height.value();
    let carried = moving(&mut w, (CARRIED, CARRIED), DVec3::new(0.0, 1.0 + h, 0.0), DVec3::Y * 0.1);
    let ground = body(&mut w, 0.0, 0.0, DVec3::ZERO);
    let ends = (Hitch { body: carried, point: DVec3::NEG_Y }, Hitch { body: ground, point: DVec3::ZERO });
    let rubber = Rates { springs: [1.6e5, 0.0, 1.6e5], dampers: [0.0, damped, 0.0], mounts: [0.0, 6.0e6, 0.0] };
    let mut aired = Aired::new(&mut w, ends, rubber, spring, valve).unwrap();
    // Over its last two bounces.
    let (mut last, tail) = (0.0, 411 * steps / 240);
    let up = (0..seconds * steps)
        .map(|k| {
            assert!(aired.sense(&w, &mut net));
            net.solve(dt).unwrap();
            assert!(aired.push(&mut w, &net));
            if k > steps {
                let at = w.pose(carried).unwrap().position;
                w.apply_force(carried, DVec3::NEG_Y * (more * G), at);
            }
            w.step();
            if k >= seconds * steps - tail {
                last += aired.load(&w).value() / f64::from(tail);
            }
            assert!(aired.finish(&w, &mut net, dt));
            net.commit();
            aired.height(&w).unwrap().0.value()
        })
        .collect();
    let weight = (CARRIED + more) * G;
    assert!((last / weight - 1.0).abs() < 0.02, "{last} N carried of {weight}");
    up
}

/// Eight tonnes on a coach's air spring bounce as fast as by hand, `√(γ p A² / V) / 2π √m` with its tank's air in `V`: 1.17 Hz, as
/// Dusza's coach does on 430 kN/m. The pipe takes the bounce out of it, some 2 % of critical at so small a bounce, and the step
/// takes nothing: at four times the steps it is as deep two seconds on.
#[test]
fn a_body_on_an_air_spring_bounces_as_by_hand() {
    let goes = |steps: u32| {
        let up = rides(false, (0.0, 0.0), (12, steps));
        let second = usize::try_from(steps).unwrap();
        // Half of how far it goes up and down over the second from `from`, and where it does so about.
        let deep = |from: usize| {
            let part = &up[from..from + second];
            let [lo, hi] = part.iter().fold([f64::MAX, f64::MIN], |[lo, hi], h| [lo.min(*h), hi.max(*h)]);
            (0.5 * (hi - lo), 0.5 * (hi + lo))
        };
        let end = deep(11 * second).1;
        let crossed: Vec<usize> =
            up.windows(2).enumerate().filter(|(_, w)| (w[0] - end) * (w[1] - end) < 0.0).map(|(k, _)| k).collect();
        let hertz = f64::from(steps) / f64::from(u32::try_from(crossed[2] - crossed[0]).unwrap());
        let [first, third, fifth] = [0, 2, 4].map(|s| deep(s * second).0);
        println!("{hertz:.3} Hz; {first:.4} m, then {third:.4}, {fifth:.4}; stands {end:.4}");
        (hertz, third / first, end)
    };
    let (area, volume) = (0.13, 0.0386);
    let stiffness = 1.4 * (CARRIED * G / area + 101_325.0) * area * area / volume;
    let hand = libm::sqrt(stiffness / CARRIED) / core::f64::consts::TAU;
    let [(hertz, kept, end), (_, finer, _)] = [goes(240), goes(960)];
    assert!((hertz / hand - 1.0).abs() < 0.06, "{hertz} Hz for {hand}");
    assert!(kept < 0.9 && (kept / finer - 1.0).abs() < 0.03, "{kept} of it left, {finer} at 960");
    assert!((end - 0.2).abs() < 2e-3, "{end}");
}

/// Two tonnes more, a full coach's share, press it down until its valve has brought it back to within a millimetre of its slack,
/// as soon at four times the steps; without the valve it stays down.
#[test]
fn a_loaded_body_is_brought_back_to_its_height() {
    let (left, kept) = (rides(false, (1_600.0, SHOCKS), (8, 240)), rides(true, (1_600.0, SHOCKS), (60, 240)));
    let least = |up: &[f64]| up.iter().copied().fold(f64::INFINITY, f64::min);
    let level = |up: &[f64], steps: f64| {
        f64::from(u32::try_from(up.iter().rposition(|h| (h - 0.2).abs() > 0.005).unwrap()).unwrap()) / steps
    };
    let finer = level(&rides(true, (1_600.0, SHOCKS), (60, 960)), 960.0);
    let back = level(&kept, 240.0);
    println!("down to {:.3} and {:.3}; level again after {back:.2} s, finer {finer:.2}", least(&left), least(&kept));
    assert!(left.last().unwrap() < &0.185 && least(&kept) < 0.19, "{:?} {}", left.last(), least(&kept));
    assert!((3.0..40.0).contains(&back) && (back / finer - 1.0).abs() < 0.02, "{back} s, {finer} at 960");
}
