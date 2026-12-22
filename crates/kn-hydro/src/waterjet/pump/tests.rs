//! A pump at its design point, choked by its suction, and fed by the boat's way, by hand.

use kn_units::{CubicMetersPerSecond, KilogramsPerCubicMeter, Meters, MetersPerSecond, Pascals, RadiansPerSecond};

use super::{Intake, Pump};

/// 0.8 m³/s through a 0.25 m nozzle at 110 rad/s: the jet's 16.297 m/s and 2 % ask for 13.814 m of head.
fn pump() -> Pump {
    Pump {
        nozzle: Meters::new(0.25),
        speed: RadiansPerSecond::new(110.0),
        flow: CubicMetersPerSecond::new(0.8),
        head: Meters::new(1.02 * (0.8_f64 / 0.049_087_385).powi(2) / (2.0 * 9.806_65)),
        efficiency: 0.88,
        shut_off: 1.6,
        suction: 4.0,
        losses: (0.3, 0.02),
    }
}

fn intake(way: f64) -> Intake {
    Intake {
        density: KilogramsPerCubicMeter::new(1025.0),
        pressures: (Pascals::new(101_325.0), Pascals::new(1_700.0)),
        depth: Meters::new(0.3),
        wet: 1.0,
        way: MetersPerSecond::new(way),
    }
}

/// At rest at its design speed it passes its design flow for `ρ g Q H / (η ω)` = 1,148 N·m, 126 kW, and flow and torque
/// follow the speed and its square. Half out of the water it takes half the torque.
#[test]
fn it_passes_its_design_flow_and_follows_the_affinity_laws() {
    let (pump, still) = (pump(), intake(0.0));
    let at = |speed: f64, intake: &Intake| pump.run(RadiansPerSecond::new(speed), intake);
    let design = at(110.0, &still);
    let by_hand = 1025.0 * 9.806_65 * 0.8 * pump.head.value() / (0.88 * 110.0);
    assert!((design.flow.value() - 0.8).abs() < 1e-7 && (design.torque.value() - by_hand).abs() < 1e-3, "{design:?}");
    let slow = at(55.0, &still);
    assert!((slow.flow.value() - 0.4).abs() < 1e-7 && (slow.torque.value() - by_hand / 4.0).abs() < 1e-3, "{slow:?}");
    let airy = at(110.0, &Intake { wet: 0.5, ..still });
    assert!((airy.torque.value() - by_hand / 2.0).abs() < 1e-3, "{airy:?}");
    assert!(at(110.0, &Intake { wet: 0.0, ..still }).torque.value() == 0.0);
}

/// At 150 rad/s and rest the intake has `99,625 / 1025 + 9.807 · 0.3 = 100.14` J/kg of suction, so 4 of suction specific speed
/// passes `(4 / 150)² · 100.14^{3/2}` = 0.7126 m³/s of the 1.091 it would: less than at 110 rad/s, for less torque.
/// The way of 12 m/s adds `0.7 · 72` = 50.4 J/kg and it runs clear again.
#[test]
fn it_cavitates_when_revved_at_rest_until_its_way_feeds_it() {
    let pump = pump();
    let still = pump.run(RadiansPerSecond::new(150.0), &intake(0.0));
    assert!((still.flow.value() - 0.712_6).abs() < 2e-4 && still.margin < 0.8, "{still:?}");
    let design = pump.run(RadiansPerSecond::new(110.0), &intake(0.0));
    assert!(design.margin > 1.0 && still.torque.value() < design.torque.value(), "{design:?} {still:?}");
    let under_way = pump.run(RadiansPerSecond::new(150.0), &intake(12.0));
    assert!(under_way.margin > 1.0 && under_way.flow.value() > 1.1, "{under_way:?}");
}
