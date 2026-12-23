//! The engine on its dynamometer, fuel by fuel and fault by fault.

use super::*;

/// Started warm on fuel `n`, its throttle pressed until it stands `open`, held at its second speed for `seconds`.
fn started(make: Make, n: usize, open: f64, seconds: f64) -> PetrolStand {
    let mut s = PetrolStand::new(make, n).unwrap();
    s.turn_key();
    s.run(5.0);
    assert!(s.reading().fires && !s.reading().cranking, "{:?}", s.reading());
    s.throttle = open;
    s.run(seconds);
    s
}

/// Wide open at 1,800 rpm the V8 pulls some 9 to 11 bar of mean pressure. Natural gas costs it a tenth of
/// that: less than in an engine that does not knock, which this one does on petrol.
#[test]
fn it_pulls_by_its_fuel() {
    let pull = |n| started(Make::Eight, n, 1.0, 15.0).reading().torque;
    let [petrol, e85, _, lpg, gas] = core::array::from_fn(pull);
    println!("petrol {petrol:.0} N·m, E85 {e85:.0}, LPG {lpg:.0}, natural gas {gas:.0}");
    assert!((380.0..470.0).contains(&petrol), "{petrol}");
    assert!((0.83..0.92).contains(&(gas / petrol)) && lpg < petrol && lpg > gas && e85 > petrol);
}

/// At a light load half its cylinders rest, it burns less for the same work, and pressed wide open they are all back.
#[test]
fn four_of_eight_rest() {
    let mut s = started(Make::Eight, 0, 0.01, 10.0);
    let r = *s.reading();
    assert!((r.working - 0.5).abs() < 1e-9 && r.rpm > 1_700.0, "{r:?}");
    let resting = r.fuel.1;
    assert_eq!(s.rest(), Some(false));
    s.run(10.0);
    let all = s.reading().fuel.1;
    println!("{:.1} % of the fuel's heat with four, {:.1} % with eight", 100.0 * resting, 100.0 * all);
    assert!(s.reading().working > 0.99 && resting > 1.05 * all, "{resting} {all}");
}

/// Neat ethanol will not start it at -5 °C. Two hours on its block heater, it does; and E85 starts it as it is.
#[test]
fn ethanol_wants_a_warm_block() {
    let start = |n: usize, heated: bool| {
        let mut s = PetrolStand::new(Make::Eight, n).unwrap();
        assert!(s.stand());
        if heated {
            s.heat();
            // Its block's heat over two hours, at once.
            let (holds, _, heater) = BLOCK;
            s.water += heater / 2.0 * (1.0 - libm::exp(-2.0 * 7_200.0 / holds));
        }
        s.throttle = 0.04;
        s.turn_key();
        s.run(6.0);
        s.reading().fires && !s.reading().cranking
    };
    assert!(!start(2, false) && start(2, true) && start(1, false) && start(0, false));
}

/// Two plugs off, the catalyst burns what they send it: flat out it melts, and chokes the engine.
#[test]
fn dead_plugs_melt_its_catalyst() {
    let mut s = started(Make::Eight, 0, 0.02, 120.0);
    let r = *s.reading();
    assert!(r.catalyst.is_some_and(|(t, aged, _)| t > 350.0 && aged < 0.01) && r.nox[1] < 0.2 * r.nox[0], "{r:?}");
    let sound = started(Make::Eight, 0, 1.0, 20.0).reading().torque;
    s.pull_plug();
    s.pull_plug();
    s.pull_plug();
    s.press(true);
    s.throttle = 1.0;
    s.hold(true);
    s.hold(true);
    s.run(240.0);
    let r = *s.reading();
    println!("{:?} with three of eight dead: {:.0} N·m of {sound:.0}", r.catalyst, r.torque);
    assert!(r.catalyst.is_some_and(|c| c.2), "{r:?}");
}

/// Its cracked manifold makes its sensor smell air that its cylinders never had: it runs rich, and gives more unburnt fuel.
#[test]
fn a_cracked_manifold_makes_it_run_rich() {
    let mut s = started(Make::Eight, 0, 0.01, 10.0);
    let before = *s.reading();
    assert!(s.crack());
    s.run(10.0);
    let r = s.reading();
    assert!((before.lambda - 1.0).abs() < 1e-9 && r.lambda < 0.98 && r.unburnt[1] > 2.0 * before.unburnt[1], "{r:?}");
}

/// The radial gives what an engine of its size and time does: 7 to 9.5 bar of mean pressure wide open, some 200 kW at 2,200 rpm.
#[test]
fn the_radial_pulls_like_one() {
    let mut s = started(Make::Nine, 0, 1.0, 5.0);
    s.hold(true);
    s.hold(true);
    s.run(15.0);
    let r = s.reading();
    let bar = r.torque * 4.0 * PI / s.engine().spec.geometry.displacement().value() / 1e5;
    println!("{:.0} N·m, {bar:.1} bar, {:.0} kW at {:.0} rpm", r.torque, r.power, r.rpm);
    assert!((7.0..9.5).contains(&bar) && (170.0..290.0).contains(&r.power) && r.catalyst.is_none(), "{r:?}");
}
