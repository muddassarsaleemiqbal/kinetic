//! The one query against ISO 2533's table, and its wind against the sum of the models it composes.

use kn_math::DVec3;
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Seconds};

use super::{Air, AtmoQuery, Cloud, CloudDeck, curl, sample_atmo};
use crate::SurfaceWeather;
use crate::turbulence::{Drifting, FrozenField, scales, turbulence};
use crate::wake::{DownwashEmitter, VortexSegment};
use crate::wind::{Downburst, GustPacket, Orography, height_factor, mean_wind};

fn still() -> Air<'static> {
    Air {
        weather: SurfaceWeather::STANDARD,
        humidity: 0.0,
        wind10: DVec3::ZERO,
        roughness: Meters::new(0.03),
        high_sigma: MetersPerSecond::new(1.5),
        decks: Default::default(),
        cloud: Cloud::default(),
        shelters: &[],
        gusts: &[],
        bursts: &[],
        field: None,
        emitters: &[],
        vortices: &[],
    }
}

fn at(pos: DVec3) -> AtmoQuery {
    AtmoQuery {
        pos,
        terrain_y: Meters::ZERO,
        orography: Orography::FLAT,
        char_span: Meters::ZERO,
        exclude_emitter: None,
    }
}

/// Dry still air at 1 000 m on the standard day is ISO 2533's table row (281.651 K, 89 876.3 Pa, 1.111 66 kg/m³,
/// 336.435 m/s, 1.757 9e-5 Pa·s) to its printed places, with no wind and no icing water.
#[test]
fn still_dry_air_is_iso_2533() {
    let s = sample_atmo(&still(), &at(DVec3::new(0.0, 1000.0, 0.0)), Seconds::new(0.0));
    assert!((s.temperature.value() - 281.651).abs() < 5e-4);
    assert!((s.pressure.value() - 89_876.3).abs() < 0.05);
    assert!((s.density.value() - 1.111_66).abs() < 5e-6);
    assert!((s.speed_of_sound.value() - 336.435).abs() < 5e-4);
    assert!((s.dynamic_viscosity.value() - 1.757_9e-5).abs() < 5e-10);
    assert!(s.wind_vel == DVec3::ZERO && s.water.value() == 0.0);
}

/// Cloud water reaches the sample only between −40 °C and 0 °C: at 3 000 m on the standard day (268.66 K) it does,
/// at sea level (288.15 K) and at 12 km (216.65 K) it does not.
#[test]
fn icing_water_only_between_minus_40_and_0_celsius() {
    let water = KilogramsPerCubicMeter::new(0.5e-3);
    let air = Air { cloud: Cloud { water, droplet: Meters::new(20e-6) }, ..still() };
    let read = |y: f64| sample_atmo(&air, &at(DVec3::new(0.0, y, 0.0)), Seconds::new(0.0));
    assert!(read(3000.0).water == water && read(3000.0).droplet.value() == 20e-6);
    assert!(read(0.0).water.value() == 0.0 && read(12_000.0).water.value() == 0.0);
}

/// The wind is the mean wind, every gust and burst, the frozen turbulence, every rotor but the excluded one and every vortex
/// segment, added in that order: equal to the models called one by one, to the last bit.
#[test]
fn wind_is_the_sum_of_its_parts() {
    let field = FrozenField::new(9, Meters::new(60.0));
    let drifting = Drifting { field: &field, by: DVec3::new(54.0, 0.0, 18.0) };
    let gusts = [GustPacket {
        front: DVec3::new(-50.0, 0.0, 0.0),
        axis: DVec3::X,
        speed: MetersPerSecond::new(8.0),
        start: Seconds::new(0.0),
        gradient: Meters::new(30.0),
        peak: DVec3::new(4.0, 1.0, 0.0),
    }];
    let bursts = [Downburst {
        middle: DVec3::new(-900.0, 0.0, 0.0),
        born: Seconds::new(-200.0),
        peak: MetersPerSecond::new(12.0),
        moves: DVec3::X,
    }];
    let emitters = [DownwashEmitter {
        hub: DVec3::new(5.0, 20.0, 0.0),
        wake: DVec3::NEG_Y,
        radius: Meters::new(5.0),
        induced: MetersPerSecond::new(10.0),
    }];
    let vortices = [VortexSegment {
        from: DVec3::new(-100.0, 15.0, 30.0),
        to: DVec3::new(100.0, 15.0, 30.0),
        circulation: 200.0,
        core: Meters::new(2.0),
        born: Seconds::new(0.0),
        decay: Seconds::new(60.0),
    }];
    let air = Air {
        wind10: DVec3::new(9.0, 0.0, 3.0),
        field: Some(drifting),
        gusts: &gusts,
        bursts: &bursts,
        emitters: &emitters,
        vortices: &vortices,
        ..still()
    };
    let (p, now) = (DVec3::new(2.0, 12.0, 4.0), Seconds::new(9.0));
    let z = Meters::new(12.0);
    let w20 = kn_math::det::hypot(9.0, 3.0) * height_factor(Meters::new(6.096), Meters::new(0.03));
    let s = scales(z, MetersPerSecond::new(w20), MetersPerSecond::new(1.5));
    let mut want = mean_wind(air.wind10, z, air.roughness, &Orography::FLAT, 1.0);
    want += gusts[0].at(p, now);
    want += bursts[0].at(p, z, now);
    want += turbulence(&drifting, p, &s);
    let own = want + vortices[0].velocity_at(p, now);
    want += emitters[0].velocity_at(p, Meters::ZERO);
    want += vortices[0].velocity_at(p, now);
    let q = at(p);
    assert!(sample_atmo(&air, &q, now).wind_vel == want);
    let skip = AtmoQuery { exclude_emitter: Some(0), ..q };
    assert!(sample_atmo(&air, &skip, now).wind_vel == own);
}

/// Half the curl of a solid-body rotation `Ω × r` is `Ω` exactly (central differences are exact on a linear field).
#[test]
fn rotation_rate_of_a_solid_body_spin() {
    let omega = DVec3::new(0.1, -0.2, 0.3);
    let rate = curl(|r| omega.cross(r), DVec3::new(3.0, -1.0, 7.0), 2.0);
    let got = DVec3::new(rate[0].value(), rate[1].value(), rate[2].value());
    assert!((got - omega).length() < 1e-15, "{got:?}");
}

/// A deck of 0.2 g/m³ from 1 km to 2 km, on a day whose air falls below freezing under it: in it at 1.5 km water ices, a little less of it than its whole as some is
/// ice already, `(T + 40) / 40`; under it and over it there is none.
#[test]
fn a_deck_ices_what_is_in_it() {
    let water = KilogramsPerCubicMeter::new(2e-4);
    let deck = CloudDeck {
        span: [Meters::new(1_000.0), Meters::new(2_000.0)],
        cloud: Cloud { water, droplet: Meters::new(20e-6) },
    };
    let mut air = Air { decks: [deck, CloudDeck::default()], ..still() };
    air.weather.temperature_offset = kn_units::DeltaKelvin::new(-10.0);
    let at = |y: f64| sample_atmo(&air, &at(DVec3::Y * y), Seconds::new(0.0));
    let inside = at(1_500.0);
    let liquid = (inside.temperature.value() - 233.15) / 40.0;
    assert!((inside.water.value() - 2e-4 * liquid).abs() < 1e-12 && liquid > 0.8 && liquid < 1.0, "{liquid}");
    assert_eq!((at(900.0).water.value(), at(2_100.0).water.value()), (0.0, 0.0));
}
