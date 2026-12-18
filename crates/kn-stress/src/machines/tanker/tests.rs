//! ST-06 on rails: two tank wagons, bare and with three baffles, braked from 10 m/s on 1.14's rails.

use super::*;

/// What the run measured.
#[derive(Debug)]
struct Stop {
    /// The braking surge, N.
    surge: f64,
    /// The largest push from 2 s after the stop, N.
    held: f64,
    /// The largest push within 1 s of the stop, N.
    jolt: f64,
    /// The run from the brake to the stop, m, and the stop's time after the brake, s.
    run: f64,
    stopped: f64,
    /// The largest deceleration over a 1 s window before the stop, m/s².
    deceleration: f64,
}

/// Brakes both wagons at 1 s and runs 25 s.
fn run() -> [Stop; 2] {
    let mut s = Siding::new(&[0, 3], 10.0).unwrap();
    let mut stops =
        [0, 1].map(|_| Stop { surge: 0.0, held: 0.0, jolt: 0.0, run: 0.0, stopped: 0.0, deceleration: 0.0 });
    let mut speeds = [[10.0; 241]; 2];
    for k in 0..(25 * 240) {
        if k == 240 {
            s.brake();
        }
        s.step();
        for (w, (stop, window)) in stops.iter_mut().zip(&mut speeds).enumerate() {
            let r = s.reading(w).unwrap();
            window.rotate_left(1);
            window[240] = r.speed;
            match r.stopped {
                None => stop.deceleration = stop.deceleration.max(window[0] - window[240]),
                Some(t) if s.time() <= t + 1.0 => stop.jolt = stop.jolt.max(r.push.abs()),
                Some(_) => {}
            }
            (stop.surge, stop.held, stop.run) = (r.surge, r.held, r.run);
            stop.stopped = r.stopped.map_or(f64::NAN, |t| t - 1.0);
        }
    }
    assert!(!s.fault(), "a row or a brake network failed");
    stops
}

/// ST-06's surge on rails: the emergency brake, building through the P distributor, stops both half-full wagons from
/// 10 m/s in about 100 m; the bare barrel's sloshing mass pushes forward on its wagon as it brakes at least three
/// times harder than the baffled one's (`machines-storage.md` §6.2), and stopped and held, its liquid still rocks the
/// wagon at least three times harder.
#[test]
fn st06_on_rails_three_baffles_cut_a_braked_wagons_surge() {
    let [bare, baffled] = run();
    println!("bare: {bare:?}\n3 baffles: {baffled:?}");
    println!("surge {:.1}x, held {:.1}x", bare.surge / baffled.surge, bare.held / baffled.held);
    assert!(bare.surge > 3.0 * baffled.surge && baffled.surge > 0.0, "surge {} against {}", bare.surge, baffled.surge);
    assert!(bare.held > 3.0 * baffled.held, "held {} against {}", bare.held, baffled.held);
    for s in [&bare, &baffled] {
        assert!((s.run - 100.0).abs() < 10.0 && s.stopped > 10.0 && s.stopped < 20.0, "{s:?}");
    }
}
