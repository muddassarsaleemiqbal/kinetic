//! The engine's brakes against hand sums on MECH-05's four.

use core::f64::consts::PI;

use super::tests::four_five;
use super::{Engine, Inputs};
use crate::combustion::TDC;

const DT: f64 = 1.0 / 240.0;

/// The engine turned at `rpm` with its accelerator shut and its brakes `on`: its torque, N·m, its exhaust manifold's pressure and its
/// boost, Pa, and its books' error.
fn turned(rpm: f64, on: [bool; 2]) -> ([f64; 3], Engine) {
    let mut e = Engine::new(four_five(), 0.0, 101_325.0, 293.15, 363.15).unwrap();
    e.fit_brakes();
    e.slowing.as_mut().unwrap().on = on;
    let (omega, mut theta, mut sum) = (rpm * PI / 30.0, 0.0, 0.0);
    let (steps, start) = (240 * 6, 240 * 4);
    for k in 0..steps {
        let out = e.step(&Inputs::warm(theta, omega, DT, 0.0));
        theta += omega * DT;
        if k >= start {
            sum += out.torque - out.damping * omega;
        }
    }
    ([sum / f64::from(steps - start), e.air.p_exhaust, e.air.p_boost], e)
}

/// Turned with no fuel it holds back by its friction and little else. A shut flap adds what its pistons push the exhaust out against,
/// `Δp V_d / 4π`; compression release adds the work of squeezing its charges, less what still pushes down on the pistons as they leave;
/// and both together are worth more than either.
#[test]
fn each_brake_holds_back_by_the_work_it_throws_away() {
    let rpm = 2_200.0;
    let [free, flap, release, both] =
        [[false, false], [false, true], [true, false], [true, true]].map(|on| turned(rpm, on));
    for (name, (r, e)) in [("free", &free), ("flap", &flap), ("release", &release), ("both", &both)] {
        let kw = -r[0] * rpm * PI / 30.0 / 1e3;
        let [ex, boost] = [r[1], r[2]].map(|p| p / 1e5);
        println!("{name}: {:.0} N·m, {kw:.0} kW, exhaust {ex:.2} bar, boost {boost:.2}, {:.0} K", r[0], e.t_exhaust);
    }
    let e = &free.1;
    let swept = e.spec.geometry.swept() * e.spec.geometry.count();
    // Friction near 2 bar of mean pressure at this speed, 4.5 l of it over 4π.
    let friction = -free.0[0];
    assert!((55.0..110.0).contains(&friction), "{friction}");
    // The flap's: the manifolds' difference over the exhaust stroke.
    let pumped = (flap.0[1] - flap.0[2]) * swept / (4.0 * PI) - (free.0[1] - free.0[2]) * swept / (4.0 * PI);
    let gained = -flap.0[0] - friction;
    assert!((3.0e5..5.0e5).contains(&(flap.0[1] - 101_325.0)), "{:.0}", flap.0[1]);
    assert!((gained / pumped - 1.0).abs() < 0.1, "{gained} against {pumped}");
    // Release: at most the isentrope's work from IVC to the top and back, `p V ((V/V_c)^0.35 − 1) / 0.35` a cylinder a cycle.
    let v = |k: usize| release.1.table.volume[k];
    let squeeze = release.0[2] * v(0) * ((v(0) / v(TDC)).powf(0.35) - 1.0) / 0.35 * 4.0 / (4.0 * PI);
    let gained = -release.0[0] - friction;
    println!("squeezing {squeeze:.0} N·m, {gained:.0} thrown away");
    assert!((0.6..0.95).contains(&(gained / squeeze)), "{gained} against {squeeze}");
    assert!(-both.0[0] > -release.0[0] && -both.0[0] > -flap.0[0]);
    // It burnt nothing with its valves held open.
    assert!(release.1.books.fuel < 1e-9 && release.0[2] > free.0[2]);
}
