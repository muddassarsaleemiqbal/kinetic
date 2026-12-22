use core::f64::consts::PI;

use kn_units::Meters;

use super::super::*;
use crate::air::AirPath;
use crate::air::runners::{Phaser, Runner, Tuning, Valves};
use crate::combustion::Timing;
use crate::friction::{ChenFlynn, OilGrade, OilPump};
use crate::spec::{Cycle, Fuel, Geometry, Layout};

const DT: f64 = 1.0 / 240.0;

/// A 2.0 L four, 86 by 86 mm, 10:1, on 95 octane.
fn four(tuning: Option<Tuning>) -> EngineSpec {
    let b = Meters::new(0.086);
    EngineSpec {
        geometry: Geometry::new(b, b, Meters::new(0.145), 10.0, 4, Cycle::FourStroke).unwrap(),
        layout: Layout::Inline,
        fuel: Fuel::petrol(95.0),
        timing: Timing::four_stroke(),
        air: AirPath {
            filter: 2_500.0 / kn_math::det::pow(0.12, 1.75),
            blower: None,
            turbo: None,
            intercooler: 0.0,
            intercooler_loss: 0.0,
            throttle: 2.4e-3,
            idle: 1e-5,
            egr: 0.0,
            egr_cooler: 0.0,
            boost_volume: 2e-3,
            intake_volume: 3e-3,
            exhaust_volume: 2e-3,
            tailpipe: 2e-3,
        },
        breathing: 0.90,
        tuning,
        friction: ChenFlynn::petrol(),
        oil: OilGrade::sae_5w30(),
        pump: OilPump::sized(4.0e5, 300.0, 5.0e5),
        reciprocating: 0.5,
        balance_shafts: true,
        inertia: 0.13,
        leak: 3e-6,
        injection: Injection::common_rail(0.0),
        spark: Spark::typical(22.0),
        boost: None,
        thermal: Thermal::default(),
        governor: None,
    }
}

/// Its brake torque with the throttle open at `rpm`, N·m, its cam's oil at `oil` Pa.
fn pull(tuning: Option<Tuning>, rpm: f64, oil: f64) -> f64 {
    let omega = rpm * PI / 30.0;
    let mut e = Engine::new(four(tuning), 0.0, 101_325.0, 293.15, 363.15).unwrap();
    let (mut theta, mut sum) = (0.0, 0.0);
    for k in 0..240 * 6 {
        let i = Inputs { oil_pressure: Some(oil), ..Inputs::warm(theta, omega, DT, 1.0) };
        let out = e.step(&i);
        theta += omega * DT;
        if k >= 240 * 4 {
            sum += out.torque - out.damping * omega;
        }
    }
    sum / 480.0
}

/// On its throttle stop a four with a fixed cam and one length of pipe pulls hardest where its pipe is tuned. With a cam that
/// moves and a flap to a short pipe it pulls harder below that and above, and no less between; with its oil gone the cam is back on
/// its stop, and what it had won at the bottom is lost.
#[test]
fn a_moving_cam_fills_the_torque_curve_at_both_ends() {
    let fixed = Tuning { runner: Runner { bore: 0.040, length: [0.6; 2] }, valves: Valves::four(0.086), phaser: None };
    let moving = Tuning { runner: Runner { bore: 0.040, length: [0.6, 0.3] }, phaser: Some(Phaser::vane()), ..fixed };
    let at = [1500.0, 3000.0, 4300.0, 5500.0, 6500.0].map(|rpm| {
        let row = [pull(None, rpm, 4e5), pull(Some(fixed), rpm, 4e5), pull(Some(moving), rpm, 4e5)];
        println!("{rpm} rpm: {row:.1?} N·m");
        row
    });
    let dry = pull(Some(moving), 1500.0, 0.8e5);
    println!("on 0.8 bar of oil {dry:.1}");
    let [low, _, tuned, _, high] = at;
    assert!(tuned[1] > low[1] * 1.2 && tuned[1] > high[1] * 1.05, "it is not tuned: {at:?}");
    assert!(low[2] > low[1] * 1.04 && high[2] > high[1] * 1.03, "the cam and the flap win nothing: {at:?}");
    assert!(at.iter().all(|r| r[2] > r[1] * 0.995), "{at:?}");
    assert!(dry < low[2] * 0.97, "{dry} after {}", low[2]);
}
