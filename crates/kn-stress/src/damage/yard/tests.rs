//! The yard's courses.

use super::*;

fn run(yard: &mut FireYard, seconds: u32) -> YardReading {
    for _ in 0..seconds * 60 {
        yard.frame();
    }
    yard.reading()
}

/// Lit in 3 m/s, the leak lights the tank and, once that lets its fuel go, both tyres downwind, not the two upwind; the
/// car's pack runs away cell by cell within some minutes and burns with it, 1.4 kg of hydrogen fluoride in all.
#[test]
fn a_leak_takes_the_lorry_and_the_car_beside_it() {
    let mut y = FireYard::new();
    let unlit = run(&mut y, 20);
    assert!(!unlit.puddle.1 && unlit.heat <= 0.0 && unlit.puddle.0 > 0.5, "{unlit:?}");
    y.light();
    let r = run(&mut y, 120);
    // Two minutes in, the tyres still hold their air; their walls are 14 mm thick.
    assert!(r.burst.0 == 0 && r.burst.1 > 60.0, "{r:?}");
    assert!(r.puddle.1 && r.tank.0 && r.tyres == (2, 0) && r.heat > 10.0 && r.pack.0 < 20, "{r:?}");
    let mut gone = Vec::new();
    for _ in 0..24 {
        gone.push(run(&mut y, 10).pack.0);
    }
    assert!(y.reading().burst.0 >= 2, "{:?}", y.reading());
    let part = gone.iter().filter(|n| (1..96).contains(*n)).count();
    let r = y.reading();
    assert!(part >= 2 && r.pack.0 >= 90 && r.pack.2 > 0.5 && r.fluoride > 500.0, "{gone:?} {r:?}");
    // The puddle, both downwind tyres and the pack still burn; the tank has burned away and let its fuel go.
    let flames = y.parts().iter().filter(|p| p.part == Part::Flame).count();
    assert!(flames == 4 && !r.tank.0 && r.tank.1 < 16.0, "{flames} {r:?}");
}

/// In the wind the other way the tank and the car are upwind, and the car's pack never runs away. The leak stopped and foam
/// laid before the tank is alight, the fire is out in seconds.
#[test]
fn the_wind_and_the_hand_decide() {
    let mut y = FireYard::new();
    for _ in 0..7 {
        y.blow(false);
    }
    let _ = run(&mut y, 5);
    y.light();
    let r = run(&mut y, 300);
    assert!(r.wind < 0.0 && !r.tank.0 && r.pack.0 == 0 && r.puddle.1, "{r:?}");
    let mut y = FireYard::new();
    let _ = run(&mut y, 5);
    y.light();
    let _ = run(&mut y, 4);
    (y.leaking, y.foamed) = (false, true);
    let r = run(&mut y, 10);
    assert!(r.heat <= 0.0 && !r.puddle.1, "{r:?}");
}
