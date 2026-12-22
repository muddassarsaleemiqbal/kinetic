//! Water in the cylinders and oil down the guides: the four on its flywheel, stopped, left and started again.

use core::f64::consts::PI;

use super::knock::petrol;
use super::rig::Shaft;
use super::tests::four_five;
use super::*;

const DT: f64 = 1.0 / 240.0;

/// The four on its own flywheel, and whether a piston has stood on water.
struct Turned {
    engine: Engine,
    shaft: Shaft,
    locked: bool,
}

/// A starter that stalls at 700 N·m and lets go at 32 rad/s, and nothing.
const STARTER: (f64, f64) = (700.0, 32.0);
const FREE: (f64, f64) = (0.0, 1.0);

impl Turned {
    /// Runs `seconds` with a motor of `turns` at the crank and what `change` makes of the inputs: the coolant drawn and the
    /// steam given over the last second, kg/s.
    fn run(&mut self, seconds: f64, turns: (f64, f64), change: impl Fn(&mut Inputs)) -> [f64; 2] {
        let (mut time, mut mean) = (0.0, [0.0; 2]);
        while time < seconds {
            let mut i =
                Inputs::warm(self.shaft.theta, self.shaft.omega, DT, if self.shaft.omega < 80.0 { 0.4 } else { 0.05 });
            change(&mut i);
            let out = self.engine.step(&i);
            self.locked |= out.locked;
            let (stall, free) = if self.shaft.omega < turns.1 { turns } else { FREE };
            self.shaft.step(&out, stall, -stall / free, DT);
            time += DT;
            let e = out.emissions;
            // The mean over the last second.
            if time > seconds - 1.0 {
                for (sum, x) in mean.iter_mut().zip([out.coolant[0], e.steam]) {
                    *sum += x * DT;
                }
            }
        }
        mean
    }
}

/// The four stopped at `theta`, its second cylinder's gasket gone by 2 mm², left standing for `rest` s with its water at a bar.
fn stood(theta: f64, rest: f64) -> Turned {
    let mut engine = Engine::new(four_five(), theta, 101_325.0, 293.15, 353.15).unwrap();
    engine.condition_mut(1).unwrap().gasket = 2e-6;
    let shaft = Shaft { theta, omega: 0.0, inertia: engine.spec.inertia };
    let mut t = Turned { engine, shaft, locked: false };
    t.run(rest, FREE, |i| (i.water, i.fuel_on) = (1e5, false));
    t
}

/// A minute stood with its water still pressed on the hole, the cylinder has more on its piston than the 71 cm³ of its
/// clearance. The starter turns it over from four places half a turn apart. From one, that piston comes up with its valves shut
/// and the engine is locked; from the others its exhaust stroke comes first and pushes the water out, and it runs, on a dozen
/// grams a second of coolant that it blows out as steam.
#[test]
fn a_blown_gasket_steams_and_then_locks_the_engine() {
    let mut locked = 0;
    for k in 0..4 {
        let mut t = stood(f64::from(k) * PI, 60.0);
        let holds = t.engine.spec.geometry.clearance() * 1_030.0;
        assert!(t.engine.condition(1).unwrap().pool > 0.95 * holds);
        t.run(4.0, STARTER, |i| i.water = 1e5);
        let [drawn, steam] = t.run(6.0, FREE, |i| i.water = 1e5);
        let c = *t.engine.condition(1).unwrap();
        locked += u32::from(t.locked);
        if t.locked {
            assert!(t.shaft.omega.abs() < 1e-9 && c.rod < 1e-3 && c.pool > holds, "{k}: {} {c:?}", t.shaft.omega);
        } else {
            assert!(t.shaft.omega > 60.0 && (steam / drawn - 1.0).abs() < 0.05, "{k}: {} {steam}", t.shaft.omega);
            assert!((0.005..0.015).contains(&steam), "{steam}");
        }
    }
    assert_eq!(locked, 1);
}

/// Hung on its other three cylinders at 100 rad/s when its piston meets the water, it stops within the step and the rod
/// takes what the flywheel had: `(½ J ω² − F²/2k) / F` shorter. Bent by that it lights no more: it is one short.
#[test]
fn water_met_at_speed_bends_the_rod() {
    let mut t = stood(0.0, 0.0);
    t.engine.condition_mut(1).unwrap().gasket = 0.0;
    t.shaft.omega = 100.0;
    let mut met = 0.0;
    while !t.locked && t.shaft.theta < 8.0 * PI {
        t.engine.condition_mut(1).unwrap().pool = 0.12;
        met = t.shaft.omega;
        t.run(DT, FREE, |_| ());
    }
    let g = t.engine.spec.geometry;
    let load = 540e5 * PI / 4.0 * g.bore * g.bore;
    let by_hand = 0.5 * t.engine.spec.inertia * met * met / load - 0.5 * 3e-3 * g.rod;
    let c = t.engine.condition(1).unwrap();
    assert!(t.locked && t.shaft.omega < 0.01 * met && (c.rod / by_hand - 1.0).abs() < 1e-6, "{c:?} {by_hand}");
    assert!(c.rod > 0.01 && !c.lights(&g) && t.engine.condition(0).unwrap().lights(&g), "{c:?}");
}

/// A petrol four on the overrun, its valve stem seals leaking ten times what new ones do, smokes a seventh of a gram a second blue on
/// the manifold's vacuum; with its throttle open there is none, and it smokes as one with new seals does.
#[test]
fn worn_stem_seals_smoke_on_the_overrun() {
    let blue = |demand: f64, seals: f64| {
        let mut e = Engine::new(petrol(95.0, 25.0, true, 1.0e5), 0.0, 101_325.0, 293.15, 363.15).unwrap();
        (0..4).for_each(|k| e.condition_mut(k).unwrap().seals = seals);
        let omega = 3_000.0 * PI / 30.0;
        let mut i = Inputs::warm(0.0, omega, DT, demand);
        let mut last = 0.0;
        for _ in 0..1_200 {
            last = e.step(&i).emissions.blue;
            i.theta += omega * DT;
        }
        last
    };
    // √(0.97 bar) of vacuum on four cylinders nine times past new.
    assert!((blue(0.0, 10.0) / (4e-6 * 36.0 * 0.984) - 1.0).abs() < 0.01, "{}", blue(0.0, 10.0));
    assert!(blue(0.0, 1.0) < 1e-6 && (blue(1.0, 10.0) - blue(1.0, 1.0)).abs() < 1e-9);
}
