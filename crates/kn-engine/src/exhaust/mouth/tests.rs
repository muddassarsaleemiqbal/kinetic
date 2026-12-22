//! The tailpipe, its steam and its rain cap, by hand.

use core::f64::consts::PI;

use super::*;
use crate::exhaust::{RainCap, Steam};

/// Air at `celsius` and `humidity`, at sea level.
fn air(celsius: f64, humidity: f64) -> Outside {
    Outside { pressure: 101_325.0, temperature: celsius + 273.15, humidity }
}

/// A 4.5 L diesel's pipe, 105.6 mm wide: idling on a −10 °C morning its gas leaves at 81 °C and 3.90 m/s in whole puffs; at full load
/// on a 20 °C day at 424 °C and 33.9 m/s, half smoothed. A tenth of a gram of soot a second then stops 26.7 % of the light. By hand,
/// from `T = Tₐ + (Tₑ − Tₐ) e^(−20.6 / ṁ c_p)` and Beer and Lambert's law.
#[test]
fn an_engine_puffs_at_idle_and_blows_at_full_load() {
    let pipe = Mouth::sized(4.5, 2_200.0 * PI / 30.0);
    assert!((pipe.bore - 0.105_55).abs() < 1e-5, "{pipe:?}");
    let gas = |flow, temperature, black| Emissions { flow, temperature, black, ..Emissions::default() };
    let idle = pipe.breathe(&gas(0.034, 420.0, 2e-6), 25.5, &air(-10.0, 0.8));
    assert!((idle.temperature - 354.454).abs() < 0.01 && (idle.speed - 3.901).abs() < 1e-3, "{idle:?}");
    let load = pipe.breathe(&gas(0.15, 750.0, 1e-4), 73.3, &air(20.0, 0.5));
    assert!((load.temperature - 697.268).abs() < 0.01 && (load.speed - 33.857).abs() < 1e-2, "{load:?}");
    assert!((idle.pulses.1 - 0.992_6).abs() < 1e-3 && (load.pulses.1 - 0.542_2).abs() < 1e-3, "{idle:?} {load:?}");
    assert!((load.smoke[0] - 0.266_5).abs() < 1e-3 && load.smoke[1] <= 0.0, "{load:?}");
}

/// A petrol engine idling at 127 °C through a 50 mm pipe: its gas is 9.1 % water by weight. At −10 °C and 80 % humidity steam shows from 0.30 m
/// to 25.5 m of still air, with 3.08 g/m³ of drops at its thickest; at 5 °C and 90 % from 0.68 to 10.1 m, 0.73 g/m³; at 20 °C none. By hand,
/// the mixing line searched at 400,000 points.
#[test]
fn an_exhaust_steams_in_the_cold() {
    let steam = |celsius: f64, humidity: f64| {
        let out = air(celsius, humidity);
        let hot = (400.0, vapour(&out) + 1.42 / 15.6, 101_325.0 / (R * 400.0));
        Steam::of(hot, 0.05, &out)
    };
    for (celsius, humidity, near, far, drops) in
        [(-10.0, 0.8, 0.297_6, 25.508, 3.077e-3), (5.0, 0.9, 0.684_1, 10.138, 0.725_4e-3)]
    {
        let s = steam(celsius, humidity).unwrap();
        assert!((s.reach[0] / near - 1.0).abs() < 1e-3 && (s.reach[1] / far - 1.0).abs() < 1e-3, "{s:?}");
        assert!((s.drops / drops - 1.0).abs() < 1e-3, "{s:?}");
    }
    assert!(steam(20.0, 0.95).is_none() && steam(30.0, 0.4).is_none());
}

/// A 105 mm stack's cap, 185 g: 37 L/s of steady gas at 0.93 kg/m³ holds it at 9.56°, 349 L/s at 0.5 kg/m³ at 75.0°, by hand. On an idling
/// engine's 20 L/s, half of it coming and going 25 times a second, it hardly lifts and knocks on its rim at most of the puffs.
#[test]
fn a_rain_cap_stands_in_the_jet_and_chatters_at_idle() {
    let stack = Mouth { bore: 0.105, silencer: 0.018, loss: 12.0, skin: 20.0 };
    let run = |flow: f64, density: f64, puffs: f64| {
        let mut cap = RainCap::new(stack);
        let breath = Breath {
            speed: flow / stack.area(),
            density,
            temperature: 400.0,
            pulses: (25.0, puffs),
            smoke: [0.0; 3],
            steam: None,
        };
        let (mut knocks, mut widest) = (0, 0.0_f64);
        for k in 0..2_400 {
            cap.step(&breath, 9.806_65, 1.0 / 240.0);
            if k >= 1_200 {
                knocks += u32::from(cap.struck > 0.0);
                widest = widest.max(cap.swing.0.to_degrees());
            }
        }
        (cap.swing.0.to_degrees(), knocks, widest)
    };
    for (flow, density, stands) in [(0.037, 0.93, 9.560_8), (0.349, 0.5, 75.048)] {
        let (angle, ..) = run(flow, density, 0.0);
        assert!((angle - stands).abs() < 0.1, "{angle} against {stands}");
    }
    let (_, knocks, widest) = run(0.020, 0.93, 0.5);
    assert!((60..=125).contains(&knocks) && widest < 3.0, "{knocks} knocks in five seconds, {widest}°");
}
