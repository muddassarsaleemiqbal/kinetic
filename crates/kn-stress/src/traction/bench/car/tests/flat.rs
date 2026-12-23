//! A front tyre cut at speed.

use super::{Cars, Kind, RATE, Test};

/// A saloon at 80 km/h with its left front tyre cut by 100 mm². A plain one's rim comes down on its sidewalls, and the heat of that takes it apart within some kilometres. One that runs flat carries the
/// car on, straight and at speed, with an hour or so left in it.
#[test]
fn a_run_flat_tyre_goes_on_without_air() {
    let speed = 80.0 / 3.6;
    let mut c = Cars::new(Kind::Sedan, Test::Flat { speed, run_flat: false }).unwrap();
    let mut went = 0.0;
    for _ in 0..300 * RATE {
        c.step();
        if c.reading().flat.unwrap().burst {
            went = c.reading().distance;
            break;
        }
    }
    println!("plain: {:.1?}, {went:.0} m, {:.2} m off", c.reading().flat, c.reading().off);
    assert!((1e3..6e3).contains(&went), "{:?}", c.reading());
    let mut c = Cars::new(Kind::Sedan, Test::Flat { speed, run_flat: true }).unwrap();
    for second in 0..120 {
        for _ in 0..RATE {
            c.step();
        }
        if second % 20 == 0 {
            println!(
                "{second} s: {:.1?}, {:.1} km/h, {:.3} m off",
                c.reading().flat,
                c.reading().speed * 3.6,
                c.reading().off
            );
        }
    }
    let r = c.reading();
    let flat = r.flat.unwrap();
    assert!(flat.gauge < 1e3 && !flat.down && !flat.burst, "{flat:?}");
    assert!((r.speed - speed).abs() < 1.0 && r.off.abs() < 0.3, "{r:?}");
}
