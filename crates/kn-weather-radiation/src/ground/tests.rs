//! The columns against hand values: a steady profile, the frost rate, the film freezing, the bridge freezing before
//! the road (WTH-11a) and a ten-minute time skip matching one-minute steps.

use kn_units::{
    JoulesPerCubicMeterKelvin, Kelvin, KilogramsPerSquareMeter, KilogramsPerSquareMeterSecond, Meters, MetersPerSecond,
    Pascals, Radians, Seconds, WattsPerMeterKelvin, WattsPerSquareMeter,
};

use super::{Base, Column, Layer, Skin, Surroundings, Wetness};
use crate::air::{air_mass, extraterrestrial};
use crate::clear::clear_sky;
use crate::moist::vapour;
use crate::sky::{clear_emissivity, longwave};
use crate::sun::{EPOCH, Place, Sun};

fn celsius(value: f64) -> Kelvin {
    Kelvin::from_celsius(value).unwrap()
}

fn still(air: Kelvin, vapour: Pascals, wind: f64) -> Surroundings {
    Surroundings {
        sunlight: WattsPerSquareMeter::new(0.0),
        longwave: WattsPerSquareMeter::new(0.0),
        air,
        vapour,
        pressure: Pascals::new(101_325.0),
        wind: MetersPerSecond::new(wind),
        rain: KilogramsPerSquareMeterSecond::new(0.0),
    }
}

/// A metre of k = 1 W/(m·K) on a 290 K base, its skin seeing no sun or sky (albedo 1, ε 0) and 280 K air with no
/// wind (h = 2.8 W/(m²·K)), settles where the skin's convection meets the conduction from the top cell's centre,
/// 0.95 m above the base: T = (2.8 · 280 + 290 / 0.95) / (2.8 + 1 / 0.95) = 282.732 K. In 3.6 mm/h of rain, 1 g/(m²·s)
/// that takes 4.182 W/(m²·K) more to the air's temperature, T = (6.982 · 280 + 290 / 0.95) / (6.982 + 1 / 0.95) = 281.310 K.
#[test]
fn a_column_settles_on_the_hand_profile() {
    let soil = Layer {
        thickness: Meters::new(1.0),
        conductivity: WattsPerMeterKelvin::new(1.0),
        heat_capacity: JoulesPerCubicMeterKelvin::new(2.0e6),
        cells: 10,
    };
    let skin = Skin { albedo: 1.0, emissivity: 0.0 };
    let mut column = Column::new(&[soil], skin, Base::Deep(Kelvin::new(290.0).unwrap()), Kelvin::new(285.0).unwrap());
    let around = still(Kelvin::new(280.0).unwrap(), Pascals::new(0.0), 0.0);
    for _ in 0..400 {
        column.step(Seconds::new(1.0e6), &around);
    }
    assert!((column.surface().value() - 282.732_24).abs() < 1e-4, "{}", column.surface().value());
    let rained = Surroundings { rain: KilogramsPerSquareMeterSecond::new(1e-3), ..around };
    for _ in 0..400 {
        column.step(Seconds::new(1.0e6), &rained);
    }
    assert!((column.surface().value() - 281.310_12).abs() < 1e-4, "{}", column.surface().value());
    assert_eq!(column.wet, Wetness::default());
}

/// A road skin at −3 °C under 2 °C air at 90 % humidity and 1 m/s (h = 5.8 W/(m²·K)) takes on hoarfrost at
/// (h / c_p)(q_air − q_ice(T_s)) = 5.8 / 1005 · (0.003 906 8 − 0.002 926 8) = 5.656e-6 kg/(m²·s), 0.02 mm an hour.
#[test]
fn frost_forms_at_the_hand_rate() {
    let mut road = Column::road(celsius(-3.0));
    let air = celsius(2.0);
    road.step(Seconds::new(1.0), &still(air, vapour(air, 0.9), 1.0));
    let frost = road.wet.frost.value();
    assert!((frost / 5.656e-6 - 1.0).abs() < 5e-3, "{frost}");
    assert!(road.wet.water.value() == 0.0 && road.wet.ice.value() == 0.0);
}

/// 0.05 kg/m² of water on a skin at −1 °C holding 20 kJ/(m²·K) freezes whole (room for 0.0599 kg), warming the skin
/// by 0.05 · 334,000 / 20,000 = 0.835 K; warmed to +1 °C the same ice melts back and the skin returns.
#[test]
fn a_film_freezes_and_melts_with_the_skins_heat() {
    let mut wet = Wetness { water: KilogramsPerSquareMeter::new(0.05), ..Wetness::default() };
    let mut skin = 272.15;
    wet.settle(&mut skin, 2.0e4);
    assert!((skin - 272.985).abs() < 1e-9 && (wet.ice.value() - 0.05).abs() < 1e-15 && wet.water.value() == 0.0);
    let mut warm = 274.15;
    wet.settle(&mut warm, 2.0e4);
    assert!((warm - 273.315).abs() < 1e-9 && (wet.water.value() - 0.05).abs() < 1e-15 && wet.ice.value() == 0.0);
}

/// The air of the spin-up days: 1 °C at 06:00 rising to 11 °C at 14:00, back to 6 °C at 18:00, then falling evenly
/// to 1 °C by 06:00, so the night is WTH-11a's +6 → +1 °C.
fn air_at(hour: f64) -> Kelvin {
    let hour = hour.rem_euclid(24.0);
    let value = if (6.0..14.0).contains(&hour) {
        6.0 - 5.0 * (core::f64::consts::PI * (hour - 6.0) / 8.0).cos()
    } else if (14.0..18.0).contains(&hour) {
        8.5 + 2.5 * (core::f64::consts::PI * (hour - 14.0) / 4.0).cos()
    } else {
        6.0 - 5.0 * (hour - 18.0).rem_euclid(24.0) / 12.0
    };
    celsius(value)
}

/// The weather at `clock`: the clear sky's sunlight at 50° N on the prime meridian, 80 % humidity, 2 m/s of wind.
fn weather(clock: f64, place: &Place) -> Surroundings {
    let air = air_at(clock / 3_600.0);
    let sun = Sun::at(Seconds::new(clock), place);
    let mass = air_mass(sun.zenith, place.pressure);
    let sky = clear_sky(sun.zenith, mass, Meters::new(0.0), 3.0, extraterrestrial(sun.day_of_year()));
    let wet = vapour(air, 0.8);
    Surroundings {
        sunlight: sky.global,
        longwave: longwave(clear_emissivity(wet, air), air),
        air,
        vapour: wet,
        pressure: place.pressure,
        wind: MetersPerSecond::new(2.0),
        rain: KilogramsPerSquareMeterSecond::new(0.0),
    }
}

/// Runs a road and a bridge through ten clear October days on a 10 °C subsoil, then the night from 18:00, in steps of
/// `step` seconds; returns the hours into the night each first falls below 0 °C and both at 06:00.
fn night(step: u32) -> ([Option<f64>; 2], [Kelvin; 2]) {
    let place = Place {
        latitude: Radians::new(50.0_f64.to_radians()),
        longitude: Radians::new(0.0),
        pressure: Pascals::new(101_325.0),
        temperature: Kelvin::STANDARD_AMBIENT,
    };
    let start = (2_461_328.5 - EPOCH) * 86_400.0; // 2026-10-15 00:00 UTC.
    let subsoil = celsius(10.0);
    let mut columns = [Column::road(subsoil), Column::bridge(subsoil)];
    let mut frozen = [None, None];
    let dusk = start + (10.0 * 24.0 + 18.0) * 3_600.0;
    let dt = f64::from(step);
    let mut clock = start;
    for _ in 0..(10 * 24 + 30) * 3_600 / step {
        let around = weather(clock, &place);
        clock += dt;
        for (column, freeze) in columns.iter_mut().zip(frozen.iter_mut()) {
            column.step(Seconds::new(dt), &around);
            if clock > dusk && freeze.is_none() && column.surface().value() < 273.15 {
                *freeze = Some((clock - dusk) / 3_600.0);
            }
        }
    }
    let [road, bridge] = &columns;
    (frozen, [road.surface(), bridge.surface()])
}

/// WTH-11a: on a clear night with the air falling from +6 to +1 °C the bridge deck, cooled from both faces with no
/// warm ground beneath, crosses 0 °C before the road on its warm subsoil, and ends the night the colder.
#[test]
fn wth_11a_the_bridge_freezes_before_the_road() {
    let ([road, bridge], [road_end, bridge_end]) = night(60);
    let bridge = bridge.expect("the bridge froze");
    assert!(road.is_none_or(|road| bridge < road), "bridge at {bridge} h, road at {road:?} h");
    assert!(bridge_end.value() < road_end.value(), "{} against {}", bridge_end.value(), road_end.value());
}

/// A ten-minute time-skip step lands within 0.3 K of one-minute steps after ten days and a night.
#[test]
fn a_time_skip_step_keeps_parity() {
    let (_, fine) = night(60);
    let (_, coarse) = night(600);
    for (fine, coarse) in fine.iter().zip(&coarse) {
        assert!((fine.value() - coarse.value()).abs() < 0.3, "{} against {}", fine.value(), coarse.value());
    }
}

/// A rail in high summer: 900 W/m² of sun, a 350 W/m² sky, 30 °C air at 2 m/s (h = 8.8 W/(m²·K)). Its two faces settle
/// where 540 + 280 + 383 (the ground's glow on its underside) = 2 · 0.8 σ T⁴ + 17.6 (T − 303.15): T = 318.5 K, 15.3 K over
/// the air. Track engineers reckon a rail in the sun 30 °F, 17 K, over it.
#[test]
fn a_rail_in_the_sun_stands_fifteen_degrees_over_the_air() {
    let air = celsius(30.0);
    let mut rail = Column::rail(air);
    let around = Surroundings {
        sunlight: WattsPerSquareMeter::new(900.0),
        longwave: WattsPerSquareMeter::new(350.0),
        ..still(air, Pascals::new(0.0), 2.0)
    };
    for _ in 0..600 {
        rail.step(Seconds::new(60.0), &around);
    }
    let over = (rail.surface() - air).value();
    assert!((over - 15.3).abs() < 0.2, "{over} K over the air");
}
