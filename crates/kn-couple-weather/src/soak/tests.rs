use kn_math::{DQuat, DVec3};
use kn_net::heat::{Conductance, HeatCapacity};
use kn_net::{Domain, Network};
use kn_units::{JoulesPerKelvin, Kelvin, Pascals, Seconds, SquareMeters, WattsPerKelvin, WattsPerSquareMeter};
use kn_weather_radiation::Irradiance;
use kn_weather_radiation::sky::{clear_emissivity, longwave};

use super::{Day, Panel, Soaked};

const FLUX: fn(f64) -> WattsPerSquareMeter = WattsPerSquareMeter::new;

/// Air at `air` K over ground as warm that throws no light back, `light` its direct, diffuse and global sunlight, W/m², and `wind` along x, m/s.
fn day(sun: DVec3, light: [f64; 3], longwave: f64, air: f64, wind: f64) -> Day {
    Day {
        sun: (sun, sun.y),
        sunlight: (
            Irradiance { direct: FLUX(light[0]), diffuse: FLUX(light[1]), global: FLUX(light[2]) },
            FLUX(1_361.0),
        ),
        longwave: FLUX(longwave),
        air: (Kelvin::new(air).unwrap(), DVec3::X * wind),
        vapour: Pascals::new(494.0),
        ground: (Kelvin::new(air).unwrap(), 0.0),
    }
}

const BLACK: Panel = Panel { faces: DVec3::Y, area: SquareMeters::new(1.0), takes: 0.85, emits: 0.90, passes: 0.0 };

/// WTH-10 (`weather-radiation.md` §5.1) through the seam: 900 W/m² straight down on black steel in 30 °C air that takes 10 W/(m² K), under 350 W/m² of
/// sky, settles at 68.48 °C, and through a clear night in 2 °C air at 70 % (494 Pa of vapour) at −4.36 °C.
#[test]
fn a_black_roof_bakes_by_day_and_falls_below_the_air_by_night() {
    let settles = |day: &Day, emits: f64| {
        let mut net = Network::<f64>::default();
        let roof = net.node(Domain::Thermal);
        let steel = net.add(HeatCapacity::new(roof, JoulesPerKelvin::new(4_000.0), day.air.0));
        let mut soaked = Soaked::new(&mut net, None);
        soaked.panel(&mut net, roof, Panel { emits, ..BLACK }, day.air.0);
        for _ in 0..4_000 {
            soaked.stand(&mut net, (DQuat::IDENTITY, DVec3::ZERO), day);
            net.step(Seconds::new(1.0)).unwrap();
        }
        net.get(steel).unwrap().temperature().to_celsius()
    };
    let wind = (10.0 - 2.8) / 3.0;
    let noon = settles(&day(DVec3::Y, [900.0, 0.0, 900.0], 350.0, 303.15, wind), 0.90);
    let night = longwave(
        clear_emissivity(Pascals::new(0.7 * 705.5), Kelvin::new(275.15).unwrap()),
        Kelvin::new(275.15).unwrap(),
    );
    let night = settles(&day(-DVec3::Y, [0.0; 3], night.value(), 275.15, wind), 0.92);
    assert!((noon - 68.48).abs() < 0.01 && (night + 4.36).abs() < 0.1, "{noon} and {night} °C");
}

/// A low sun from the east lights the side turned to it by the angle it makes: at 30° up, a wall square to it takes `cos 30°` of the beam, and nothing
/// once the machine has turned about.
#[test]
fn the_side_turned_to_the_sun_is_the_one_that_warms() {
    let sun = DVec3::new(libm::cos(core::f64::consts::FRAC_PI_6), libm::sin(core::f64::consts::FRAC_PI_6), 0.0);
    let lit = |yaw: f64| {
        let mut net = Network::<f64>::default();
        let (skin, cab) = (net.node(Domain::Thermal), net.node(Domain::Thermal));
        let air = Kelvin::new(293.15).unwrap();
        net.add(HeatCapacity::new(skin, JoulesPerKelvin::new(5_000.0), air));
        net.add(HeatCapacity::new(cab, JoulesPerKelvin::new(5_000.0), air));
        net.add(Conductance::new(skin, cab, WattsPerKelvin::new(5.0)));
        let mut soaked = Soaked::new(&mut net, Some(cab));
        soaked.panel(&mut net, skin, Panel { faces: DVec3::X, passes: 0.8, takes: 0.1, ..BLACK }, air);
        soaked.stand(
            &mut net,
            (DQuat::from_rotation_y(yaw), DVec3::ZERO),
            &day(sun, [800.0, 0.0, 400.0], 300.0, 293.15, 0.0),
        );
        net.get(soaked.inside.unwrap()).unwrap().power.value()
    };
    let hand = 0.8 * 800.0 * libm::cos(core::f64::consts::FRAC_PI_6);
    assert!((lit(0.0) - hand).abs() < 1e-6 * hand, "{} against {hand}", lit(0.0));
    assert!(lit(core::f64::consts::PI).abs() < 1e-9);
}
