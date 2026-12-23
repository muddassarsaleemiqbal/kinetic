use kn_net_core::{Domain, Network};
use kn_net_fluid::{AIR, AirSpring, BellowsSpec, LevellingValve, Pipe, Receiver, Walls};
use kn_units::CubicMetersPerSecondPascal;

use super::*;

/// The mass a coach's spring carries, kg.
const CARRIED: f64 = 8_000.0;

/// `CARRIED` on a coach's spring with its tank, kept at 200 mm by its valve from 9 bar or not, going up at 0.1 m/s as it starts,
/// `more`
/// kg put on it after a second: how high its spring stands every step for `seconds`.
fn rides(kept: bool, more: f64, seconds: u32) -> Vec<f64> {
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
    let mut w = World::new(Settings::default());
    let dt = w.settings().step;
    let h = spec.height.value();
    let carried = moving(&mut w, (CARRIED, CARRIED), DVec3::new(0.0, 1.0 + h, 0.0), DVec3::Y * 0.1);
    let ground = body(&mut w, 0.0, 0.0, DVec3::ZERO);
    let ends = (Hitch { body: carried, point: DVec3::NEG_Y }, Hitch { body: ground, point: DVec3::ZERO });
    let rubber = Rates { springs: [1.6e5, 0.0, 1.6e5], dampers: [0.0; 3], mounts: [0.0; 3] };
    let mut aired = Aired::new(&mut w, ends, rubber, spring, valve).unwrap();
    let steps = 240_u32;
    assert!((dt.value() * f64::from(steps) - 1.0).abs() < 1e-9);
    let (mut last, tail) = (0.0, 411);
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
            // Over its last two bounces.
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
/// Dusza's coach does on 430 kN/m. The pipe takes the bounce out of it.
#[test]
fn a_body_on_an_air_spring_bounces_as_by_hand() {
    let up = rides(false, 0.0, 12);
    let end = *up.last().unwrap();
    let crossed: Vec<usize> =
        up.windows(2).enumerate().filter(|(_, w)| (w[0] - end) * (w[1] - end) < 0.0).map(|(k, _)| k).collect();
    let hertz = 240.0 / f64::from(u32::try_from(crossed[2] - crossed[0]).unwrap());
    let (area, volume) = (0.13, 0.0386);
    let stiffness = 1.4 * (CARRIED * G / area + 101_325.0) * area * area / volume;
    let hand = libm::sqrt(stiffness / CARRIED) / core::f64::consts::TAU;
    let peak = |from: usize| up[from..from + 240].iter().fold(0.0_f64, |m, h| m.max((h - end).abs()));
    println!(
        "{hertz:.3} Hz, by hand {hand:.3}; {:.4} m, then {:.4} and {:.4}; stands {end:.4}",
        peak(0),
        peak(480),
        peak(960)
    );
    assert!((hertz / hand - 1.0).abs() < 0.06, "{hertz} Hz for {hand}");
    assert!(peak(480) < 0.7 * peak(0));
    assert!((end - 0.2).abs() < 2e-3, "{end}");
}

/// Two tonnes more, a full coach's share, press it down until its valve has brought it back within its slack; without the valve it
/// stays down.
#[test]
fn a_loaded_body_is_brought_back_to_its_height() {
    let (left, kept) = (rides(false, 1_600.0, 8), rides(true, 1_600.0, 60));
    let least = |up: &[f64]| up.iter().copied().fold(f64::INFINITY, f64::min);
    let back = kept.iter().rposition(|h| (h - 0.2).abs() > 0.005).unwrap();
    println!("down to {:.3} and {:.3}; level again after {back} steps", least(&left), least(&kept));
    assert!(left.last().unwrap() < &0.185 && least(&kept) < 0.19, "{:?} {}", left.last(), least(&kept));
    assert!((240 * 3..240 * 40).contains(&back), "{back} steps");
}
