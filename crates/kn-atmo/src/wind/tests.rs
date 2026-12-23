//! ATMO-05 (Stull 1988 §9.7; Jackson and Hunt 1975 in Taylor and Lee's form; EN 1991-1-4) and the shelter and gust
//! laws, each against its closed form by hand.

use kn_math::DVec3;
use kn_units::{Meters, MetersPerSecond, Seconds};

use super::{
    GustPacket, Orography, ShelterBox, churned, crest_speedup, height_factor, lee_shelter, mean_wind, sea_roughness,
    shelter, slope_updraft, veer,
};

const OPEN: f64 = 0.03;

fn wind_at(z: f64, terrain: &Orography) -> DVec3 {
    mean_wind(DVec3::new(10.0, 0.0, 0.0), Meters::new(z), Meters::new(OPEN), terrain, 1.0)
}

fn close(got: f64, want: f64, rel: f64) -> bool {
    ((got - want) / want).abs() <= rel
}

/// ATMO-05, flat: a 10 m/s wind over open country (z₀ = 0.03 m) is 7.23 m/s at 2 m, 10 at 10 m and 12.77 at 50 m,
/// `10 ln(z / z₀) / ln(10 / z₀)`, within 0.1 %; it stops growing at the boundary layer's 600 m top.
#[test]
fn atmo_05_the_log_profile_over_open_country() {
    for (z, want) in [(2.0, 7.23), (10.0, 10.0), (50.0, 12.77)] {
        let v = wind_at(z, &Orography::FLAT);
        assert!(close(v.length(), want, 1e-3), "{z} m: {v}");
        // At 50 m it has turned one degree from the wind at 10.
        assert!(v.y == 0.0 && (0.0..0.02).contains(&(v.z / v.x)), "{v}");
    }
    assert!(wind_at(600.0, &Orography::FLAT) == wind_at(2_000.0, &Orography::FLAT));
}

/// ATMO-05, terrain: on a ridge crest of upwind slope Φ = 0.25 and half-length 200 m, at 10 m the wind is
/// `1 + 2 · 0.25 · e^(−3 · 10 / 200)` = 1.430354 times faster; climbing a 0.2 slope it rises at
/// `10 · 0.2 · e^(−10 / 150)` = 1.871 014 m/s; 50 m behind a 30 m rise, at 2 m, the lee keeps
/// `1 − 0.75 e^(−50 / 105)(1 − 2 / 39)` = 0.558031 of it, under half the 10 m wind once the profile's 0.723 is in.
#[test]
fn atmo_05_crest_speedup_slope_updraft_and_lee_shelter() {
    let crest = Orography { hill: 0.25, half_length: Meters::new(200.0), ..Orography::FLAT };
    assert!(close(crest_speedup(Meters::new(10.0), 0.25, Meters::new(200.0)), 1.430_354, 1e-6));
    assert!(close(wind_at(10.0, &crest).x, 14.303_54, 1e-6), "{}", wind_at(10.0, &crest));
    assert!(close(crest_speedup(Meters::ZERO, 2.0, Meters::new(50.0)), 1.9, 1e-12), "steep hills cap at 0.45");
    assert!(close(slope_updraft(10.0, 0.2, Meters::new(10.0)), 1.871_014, 1e-5));
    let climb = Orography { slope: 0.2, ..Orography::FLAT };
    assert!(close(wind_at(10.0, &climb).y, 1.871_014, 1e-5), "{}", wind_at(10.0, &climb));
    let lee = lee_shelter(Meters::new(30.0), Meters::new(50.0), Meters::new(2.0));
    assert!(close(lee, 0.558_031, 1e-5), "{lee}");
    let behind = Orography { lee_rise: Meters::new(30.0), lee_distance: Meters::new(50.0), ..Orography::FLAT };
    let v = wind_at(2.0, &behind).x;
    assert!(v < 5.0 && close(v, 10.0 * 0.558_031 * 0.722_947, 1e-5), "{v}");
}

/// A 3 m solid wall across a wind along x: 6 m behind it at 1 m the wind keeps
/// `1 − 0.85 e^(−6 / 10.5)(1 − 1 / 3.9)` = 0.643 069 of itself; upwind, past its end, past 8 heights and above 1.3
/// heights it keeps all of it; the same wall turned a quarter turn with its sides swapped shelters the same; inside a
/// closed building the air is still, and with half its wall open it gets half the wind.
#[test]
fn walls_and_buildings_shelter_their_lee() {
    let wind = DVec3::new(10.0, 0.0, 0.0);
    let wall = ShelterBox {
        base: DVec3::ZERO,
        half_length: Meters::new(0.25),
        half_width: Meters::new(10.0),
        height: Meters::new(3.0),
        yaw: 0.0,
        eta: 0.15,
        open: 0.0,
        doors: None,
    };
    let at = |x: f64, z: f64, h: f64, b: &ShelterBox| b.factor(DVec3::new(x, h, z), Meters::new(h), wind);
    assert!(close(at(6.25, 0.0, 1.0, &wall), 0.643_069, 1e-5), "{}", at(6.25, 0.0, 1.0, &wall));
    for (x, z, h) in [(-6.0, 0.0, 1.0), (6.25, 11.0, 1.0), (24.5, 0.0, 1.0), (6.25, 0.0, 4.0)] {
        assert!(at(x, z, h, &wall) == 1.0, "({x}, {z}, {h}): {}", at(x, z, h, &wall));
    }
    let turned = ShelterBox {
        half_length: Meters::new(10.0),
        half_width: Meters::new(0.25),
        yaw: core::f64::consts::FRAC_PI_2,
        ..wall
    };
    assert!((at(6.25, 3.0, 1.0, &turned) - at(6.25, 3.0, 1.0, &wall)).abs() < 1e-12);
    let hangar =
        ShelterBox { half_length: Meters::new(20.0), half_width: Meters::new(15.0), height: Meters::new(10.0), ..wall };
    assert!(at(0.0, 0.0, 2.0, &hangar) == 0.0);
    assert!(at(0.0, 0.0, 2.0, &ShelterBox { open: 0.5, ..hangar }) == 0.5);
    // Its doors 60° off the wind let in half of what they would in the wind's eye, and none on its lee side.
    let doors = |looks: f64| at(0.0, 0.0, 2.0, &ShelterBox { open: 0.5, doors: Some(looks.to_radians()), ..hangar });
    assert!(
        [(180.0, 0.5), (120.0, 0.25), (0.0, 0.0)].into_iter().all(|(looks, lets)| (doors(looks) - lets).abs() < 1e-9)
    );
    let both = shelter(&[wall, hangar], DVec3::new(6.25, 1.0, 0.0), Meters::new(1.0), wind);
    assert!(both == 0.0, "inside the hangar wins: {both}");
}

/// A "1 − cos" gust of 5 m/s up over H = 30 m, advecting at 10 m/s from x = 0: at x = 50 m it peaks 8 s on, is half
/// at s = 15 m, and gone before its front and after 2H; 10 m further on a boom it is 3.75 m/s at that moment,
/// `5 · (1 − cos(2π/3)) / 2`. A gradient shorter than 9 m is taken as 9.
#[test]
fn gusts_rise_and_fall_as_one_minus_cosine_and_travel_with_the_wind() {
    let gust = GustPacket {
        front: DVec3::ZERO,
        axis: DVec3::X,
        speed: MetersPerSecond::new(10.0),
        start: Seconds::ZERO,
        gradient: Meters::new(30.0),
        peak: DVec3::new(0.0, 5.0, 0.0),
    };
    let at = |x: f64, t: f64| gust.at(DVec3::new(x, 0.0, 0.0), Seconds::new(t)).y;
    assert!((at(50.0, 8.0) - 5.0).abs() < 1e-12);
    assert!((at(50.0, 6.5) - 2.5).abs() < 1e-12);
    assert!(at(50.0, 4.9) == 0.0 && at(50.0, 11.1) == 0.0);
    assert!((at(60.0, 8.0) - 3.75).abs() < 1e-12, "{}", at(60.0, 8.0));
    let short = GustPacket { gradient: Meters::new(5.0), ..gust };
    assert!((short.at(DVec3::new(50.0, 0.0, 0.0), Seconds::new(5.9)).y - 5.0).abs() < 1e-12);
}

/// Over a sea of 0.003 m (EN 1991-1-4's category 0) the wind 10 m up is `(0.003 / 0.03)^0.07 ln(10 / 0.003) / ln(10 / 0.03)` = 1.188 of the open country's by hand, over a wood of 1 m `1.2782 · 2.3026 / 5.8091` = 0.507. The sea's own
/// roughness under 15 m/s of that wind answers Charnock's law, by hand 0.98 mm; in a breath of air it is smooth water's `0.11 ν / u*`. Aloft the wind is turned to the right, by 20° at most over a wood.
#[test]
fn the_sea_is_smooth_until_the_wind_roughens_it() {
    let at = |z: f64, z0: f64| height_factor(Meters::new(z), Meters::new(z0));
    assert!(
        close(at(10.0, 0.003), 1.188, 1e-3) && close(at(10.0, 1.0), 0.506_6, 1e-3),
        "{} {}",
        at(10.0, 0.003),
        at(10.0, 1.0)
    );
    let z0 = sea_roughness(MetersPerSecond::new(15.0)).value();
    let drags = 0.4 * 15.0 * at(10.0, z0) / (10.0 / z0).ln();
    println!("{z0} m, u* {drags} m/s");
    assert!(close(z0, 0.018 * drags * drags / 9.806_65 + 0.11 * 1.48e-5 / drags, 1e-6) && (6e-4..2e-3).contains(&z0));
    assert!((1e-5..1e-4).contains(&sea_roughness(MetersPerSecond::new(1.0)).value()));
    let turned = |z: f64, z0: f64| veer(Meters::new(z), Meters::new(z0)).value().to_degrees();
    assert!(
        turned(10.0, 1.0) == 0.0 && close(turned(700.0, 1.0), 20.0, 1e-5) && close(turned(700.0, 2e-4), 10.0, 1e-5)
    );
    let aloft = mean_wind(DVec3::X * 10.0, Meters::new(700.0), Meters::new(1.0), &Orography::FLAT, 1.0);
    assert!(aloft.z > 0.0 && close((aloft.z / aloft.x).atan().to_degrees(), 20.0, 1e-5), "{aloft}");
}

/// 50 m behind a 30 m rise the wind loses `0.75 e^(−50 / 105)` = 0.466 of itself on the ground, so its wake shakes by 0.17 of that, 0.079 of the wind, up to 39 m and half that at `1.25 · 39`; past 8 heights, in front of it and over it there is none; and a
/// wall's wake is the same law.
#[test]
fn the_air_is_rough_in_a_lee() {
    let behind = |d: f64| Orography { lee_rise: Meters::new(30.0), lee_distance: Meters::new(d), ..Orography::FLAT };
    let at = |d: f64, z: f64| behind(d).churns(Meters::new(z));
    assert!(close(at(50.0, 2.0), 0.079_19, 1e-3) && close(at(50.0, 48.75), 0.039_6, 1e-3), "{}", at(50.0, 2.0));
    assert!(at(250.0, 2.0) == 0.0 && at(50.0, 60.0) == 0.0 && Orography::FLAT.churns(Meters::new(2.0)) == 0.0);
    let wall = ShelterBox {
        base: DVec3::ZERO,
        half_length: Meters::new(0.25),
        half_width: Meters::new(40.0),
        height: Meters::new(30.0),
        yaw: 0.0,
        eta: 0.25,
        open: 0.0,
        doors: None,
    };
    let gusts = |x: f64| churned(&[wall], DVec3::new(x, 2.0, 0.0), Meters::new(2.0), DVec3::X * 10.0);
    assert!((gusts(50.25) - at(50.0, 2.0)).abs() < 1e-12 && gusts(-50.0) == 0.0 && gusts(0.0) == 0.0);
}
