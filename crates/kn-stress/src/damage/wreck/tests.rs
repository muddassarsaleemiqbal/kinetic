use super::super::yard::Part;
use super::{Wreck, WreckReading};

fn run(w: &mut Wreck, seconds: u32) -> WreckReading {
    for _ in 0..60 * seconds {
        w.frame();
    }
    assert!(w.settled);
    w.reading().unwrap()
}

/// At 15 km/h the crush box takes it and nothing behind it is touched. At 30 the radiator is holed: the coolant runs down to
/// the hole in four minutes and, left running, the engine boils the rest away and its metal climbs past any it is meant
/// to stand.
#[test]
fn a_slow_crash_boils_the_engine_that_is_left_running() {
    let mut w = Wreck::new(15.0, 400.0).unwrap();
    let r = run(&mut w, 60);
    assert!(r.broken == [false; 4] && r.engine.coolant.0 > 16.0 && r.heat <= 0.0, "{r:?}");
    let mut w = Wreck::new(30.0, 250.0).unwrap();
    let r = run(&mut w, 240);
    assert!(r.broken == [true, true, false, false] && (6.0..8.0).contains(&r.engine.coolant.0), "{r:?}");
    let r = run(&mut w, 420);
    assert!(r.engine.coolant.0 < 0.5 && r.engine.celsius[1] > 110.0 && r.engine.rpm > 1_700.0, "{r:?}");
}

/// At 60 km/h the fuel and the oil lines go too. Driven gently before it, the turbine's housing at 430 °C only smokes and
/// the engine dies for want of fuel on two dry puddles; driven hard, at 510 °C the oil lights on it, the oil the diesel, and
/// the front tyres go with them.
#[test]
fn how_hard_it_was_driven_decides_whether_it_burns() {
    let mut w = Wreck::new(60.0, 250.0).unwrap();
    let r = run(&mut w, 60);
    let [diesel, oil] = r.puddles;
    assert!(r.broken == [true; 4] && r.housing < 430.0 && !diesel.2 && !oil.2 && r.engine.rpm <= 0.0, "{r:?}");
    assert!(diesel.0 > 4.0 && oil.0 > 8.0 && r.engine.oil.1 < 6.0, "{r:?}");
    let mut w = Wreck::new(60.0, 400.0).unwrap();
    let r = run(&mut w, 40);
    assert!(r.puddles.iter().all(|p| p.2) && r.burning.0 == 2 && r.heat > 3.0, "{r:?}");
    let flames = w.parts().iter().filter(|p| p.part == Part::Flame).count();
    assert_eq!(flames, 4);
}

/// The key turned off twenty seconds into the fire stops the electric lift pump: the diesel is burnt up in a minute, where
/// with it on the fire goes on for as long as there is fuel in the tank. Foam puts the puddles out at once.
#[test]
fn turning_the_key_off_starves_it() {
    let after = |off: bool| {
        let mut w = Wreck::new(60.0, 400.0).unwrap();
        let _ = run(&mut w, 20);
        if off {
            w.turn_key();
        }
        run(&mut w, 100)
    };
    let (left, stopped) = (after(false), after(true));
    assert!(left.puddles[0].0 > 0.8 && stopped.puddles[0].0 < 0.05, "{left:?} {stopped:?}");
    let mut w = Wreck::new(60.0, 400.0).unwrap();
    let _ = run(&mut w, 5);
    w.foamed = true;
    let r = run(&mut w, 1);
    assert!(r.puddles.iter().all(|p| !p.2), "{r:?}");
}
