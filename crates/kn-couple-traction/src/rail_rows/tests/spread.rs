//! Rails spread by the wheels (`rail.md` §4.2): the wagon pushed sideways on fastened track.

use kn_rail::creep::Railhead;
use kn_rail_network::EdgeId;
use kn_units::{Meters, Newtons, NewtonsPerMeter};

use super::climb::table;
use super::wagon::{Wagon, on};

/// A rail's sideways stiffness on softwood sleepers and cut spikes: 230 kips an inch, the least of the tangent track
/// the FRA's gage widening tests measured (1994).
const STIFF: f64 = 40.4e6;
/// Aged timber's yield load, the middle of `rail.md` §4.2's 55 to 85 kN.
const YIELD: f64 = 70e3;

/// The wagon rolling at 5 m/s and pushed towards its left at its axles' height by `push` for `seconds`, on fastenings
/// giving past `YIELD`: the wagon, and the most the leading and trailing left wheels pushed their rail, N.
fn pushed(push: f64, seconds: f64) -> (Wagon, f64) {
    let mut w = on(table(), (0.0, 0.0), 0.0, 5.0, Railhead::Dry);
    assert!(w.network.fasten(EdgeId(0), NewtonsPerMeter::new(STIFF), Newtons::new(YIELD)));
    let up = w.lateral.cross(w.tangent);
    let (mut t, mut most) = (0.0, 0.0_f64);
    while t < seconds {
        let at = w.world.pose(w.body).unwrap().position - up * (super::wagon::DECK - super::wagon::R0);
        w.world.apply_force(w.body, w.lateral * (push * t.min(1.0)), at);
        w.step();
        for set in &mut w.sets {
            set.wear_track(&mut w.network);
            let [left, _] = set.pushes();
            most = most.max(-left.dot(w.lateral));
        }
        t += 1.0 / 240.0;
    }
    (w, most)
}

/// The left rail's set at every metre the wagon has run.
fn sets(w: &Wagon) -> Vec<f64> {
    let bed = w.network.bed(EdgeId(0)).unwrap();
    (0..60).map(|s| bed.set_at(Meters::new(f64::from(s))).map(Meters::value)[0]).collect()
}

/// Pushed below its fastenings' yield the rail springs back whole.
#[test]
fn rail_springs_back_below_its_yield() {
    let (w, most) = pushed(60e3, 3.0);
    eprintln!("each left wheel pushed its rail at most {:.1} kN", most / 1e3);
    assert!(most > 20e3 && most < YIELD, "{most}");
    assert!(sets(&w).iter().all(|s| *s == 0.0), "{:?}", sets(&w));
    assert!(w.sets.iter().all(|s| !s.derailed()));
}

/// Pushed past it the rail is held at its yield load and left spread where the wheels passed.
#[test]
fn rail_pushed_past_its_yield_stays_spread() {
    let (w, most) = pushed(200e3, 1.6);
    let widest = sets(&w).into_iter().fold(0.0, f64::max);
    eprintln!("pushed at most {:.1} kN; spread {:.2} mm", most / 1e3, widest * 1e3);
    assert!(widest > 1e-3, "{widest}");
    let right = w.network.bed(EdgeId(0)).unwrap().set_at(Meters::new(26.0))[1];
    assert_eq!(right.value(), 0.0, "the wheel off its flange moved its rail");
}

/// A wagon over track whose rails already stand 36 mm wide of gauge falls inside them; at 20 mm it runs through, its
/// wheels further out on their treads.
#[test]
fn wide_gauge_drops_a_wheel() {
    let run = |wide: f64| {
        let mut w = on(table(), (0.0, 0.0), 0.0, 5.0, Railhead::Dry);
        w.network.fasten(EdgeId(0), NewtonsPerMeter::new(STIFF), Newtons::new(YIELD));
        for side in [kn_rail_network::Side::Inner, kn_rail_network::Side::Outer] {
            for s in 0..21 {
                let bed = w.network.bed_mut(EdgeId(0)).unwrap();
                // Each sleeper from 30 m to 42 m on its own.
                bed.spread(Meters::new(30.0 + 0.6 * f64::from(s)), side, Meters::new(0.5 * wide));
            }
        }
        for _ in 0..720 {
            w.step();
            for set in &mut w.sets {
                set.wear_track(&mut w.network);
            }
        }
        w
    };
    let through = run(0.020);
    assert!(through.sets.iter().all(|s| !s.derailed() && s.cursor().station.value() > 25.0));
    let fallen = run(0.036);
    assert!(fallen.sets.iter().any(crate::Wheelset::derailed), "still on its rails");
}
