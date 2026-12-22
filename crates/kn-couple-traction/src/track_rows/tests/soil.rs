//! The crawler on soil: its thrust against slip by Janosi and Hanamoto's law (`tracks.md` §8, TR-01's thrust), and
//! TR-06's standstill on 30° of a ductile and of a brittle soil.

use kn_math::DVec3;
use kn_physics::{ExternalKind, RowSide};
use kn_terrain_contact::{ShearLocal, SurfaceClass};
use kn_terrain_soil::SoilKind;
use kn_track::shoe::Plate;
use kn_units::{Meters, Pascals, PascalsPerMeter, Radians};

use super::crawler::{Crawler, HEIGHT, MASS, RADIUS, RUN, crawler};
use crate::{Plane, Soil};

const STEP: f64 = 1.0 / 240.0;

/// Standard gravity (CGPM 1901), to weigh the soil.
const G: f64 = 9.806_65;

#[expect(clippy::as_conversions, reason = "test arithmetic: a whole count of steps from seconds")]
fn steps(seconds: f64) -> u32 {
    libm::round(seconds / STEP) as u32
}

/// Ground of `kind` at its reference state rising toward `+x` at `angle`, its elasticity `(young, poisson)` in the
/// middle of Das's ranges for the soil (Das, *Principles of Foundation Engineering*, 7th ed., 2010, the elastic
/// parameters of soils). The elasticity only sets the stations' tiny elastic sinkage, which these tests do not check.
fn ground(kind: SoilKind, angle: Radians, (young, poisson): (f64, f64)) -> Plane {
    let s = kind.params();
    let mut plane = Plane::slope(angle);
    plane.road.young = Pascals::new(young);
    plane.road.poisson = poisson;
    plane.road.soil = Some(Soil {
        shear: ShearLocal {
            cohesion: s.cohesion,
            friction: s.friction,
            modulus: s.shear_modulus,
            residual: s.residual_ratio,
            adhesion: s.adhesion,
        },
        class: SurfaceClass::Deformable,
        unit_weight: PascalsPerMeter::new(s.bank_density.value() * G),
        climb: Meters::new(0.0),
    });
    plane
}

/// Dense sand: Das's 34.5–55.2 MPa and 0.30–0.45.
const SAND: (f64, f64) = (44.85e6, 0.375);

/// The crawler's tracks' Mohr–Coulomb strength along on `plane`'s soil under their stations' last loads: each
/// station's cell as one plate (`kn_track::shoe::Plate::strength`).
fn strength(c: &Crawler, plane: &Plane) -> f64 {
    let soil = plane.road.soil.unwrap();
    c.tracks
        .iter()
        .flat_map(|t| {
            let cell = Plate { pitch: Meters::new(t.cell), ..t.plate };
            t.loads().into_iter().map(move |n| cell.strength(&soil.shear, soil.class, 1.0, n).value())
        })
        .sum()
}

/// Wong's thrust of a track run under uniform pressure at slip `i`, over its strength:
/// `1 − K / (i L) (1 − e^(−i L / K))` (Wong, *Theory of Ground Vehicles*, 4th ed., 2008, §2.5; `kn_track::shoe::thrust`).
fn wong(i: f64, modulus: f64) -> f64 {
    let x = i * RUN / modulus;
    1.0 - (1.0 - libm::exp(-x)) / x
}

/// The crawler on flat dense sand, its frame drawn at 0.5 m/s by a drawbar at the ground's height, its sprockets
/// turning for slip `i`: the shoes' thrust against Wong's continuous law, within TR-01's 5 % (`tracks.md` §8).
fn thrust_at(i: f64) {
    let plane = ground(SoilKind::Sand, Radians::new(0.0), SAND);
    let mut c = crawler(Radians::new(0.0));
    let speed = 0.5;
    let hitch = c.at() - DVec3::new(0.0, HEIGHT, 0.0);
    let side = RowSide::Body { body: c.frame, force: DVec3::X, point: hitch, moment: DVec3::ZERO };
    let drawn = ExternalKind::Bounded { cap: 1.0e9, slope: 0.0, rate: speed };
    c.world.add_external_row(&[side], drawn).unwrap();
    let belt = speed / (1.0 - i);
    c.drive([-belt / RADIUS, -belt / RADIUS]);
    for _ in 0..steps(3.0 * RUN / belt + 2.0) {
        c.step(&plane);
    }
    let (mut thrust, mut most, mut v, mut vb) = (0.0, 0.0, 0.0, 0.0);
    let n = steps(1.0);
    for _ in 0..n {
        c.step(&plane);
        thrust += c.tracks.iter().flat_map(|t| t.forces()).map(|f| f[0].value()).sum::<f64>();
        most += strength(&c, &plane);
        v += c.world.velocity(c.frame).unwrap().0.x;
        vb += c.tracks.iter().map(|t| t.belt_speed().value()).sum::<f64>() / 2.0;
    }
    let k = f64::from(n);
    let (thrust, most, v, vb) = (thrust / k, most / k, v / k, vb / k);
    let slip = 1.0 - v / vb;
    let modulus = SoilKind::Sand.params().shear_modulus.value();
    let hand = most * wong(slip, modulus);
    eprintln!(
        "slip {slip:.4}: thrust {thrust:.1} N against Wong's {hand:.1} N, {:+.2} %",
        (thrust / hand - 1.0) * 100.0
    );
    assert!((thrust - hand).abs() < 0.05 * hand, "{thrust} against {hand}");
}

#[test]
fn thrust_follows_janosi_at_low_slip() {
    thrust_at(0.03);
}

#[test]
fn thrust_follows_janosi_at_high_slip() {
    thrust_at(0.15);
}

/// TR-06 on soil: the braked 20 t machine parked on 30° of dense sand, the table's ductile soil. Its strength
/// `A c + W cos θ tan φ` and its grousers' walls (116 kN) hold `W sin θ` (98 kN). Parked, the slope's pull comes on
/// its shoes slowly: a hand holds the frame and lets go over 10 s, as a machine driven there and stopped would have
/// sheared its soil, and the machine settles for 20 s (`tracks.md` §8: settled first). It then holds for 60 s,
/// drifting under 0.5 mm, its shoes carrying the slope's pull.
#[test]
fn braked_crawler_holds_on_30_degrees_of_sand_for_a_minute() {
    hold(SoilKind::Sand, SAND);
}

/// The same on the soil table's sandy loam, a brittle soil (its residual 0.85 of its peak). Without the waves the
/// shoes' shear sends into the ground to damp it, a small rocking grew here, softened the soil and slid the machine
/// 15 mm (issue #130).
#[test]
fn braked_crawler_holds_on_30_degrees_of_brittle_loam_for_a_minute() {
    hold(SoilKind::Loam, SILTY_SAND);
}

/// Sandy loam's elasticity: Das's silty sand, 10.35–17.25 MPa and 0.20–0.40.
const SILTY_SAND: (f64, f64) = (13.8e6, 0.30);

fn hold(kind: SoilKind, elasticity: (f64, f64)) {
    let slope = Radians::new(30f64.to_radians());
    let plane = ground(kind, slope, elasticity);
    let mut c = crawler(slope);
    c.brake(50_000.0);
    let up = DVec3::new(libm::cos(slope.value()), libm::sin(slope.value()), 0.0);
    let g = c.world.settings().gravity.length();
    let pull = MASS * g * libm::sin(slope.value());
    let side = RowSide::Body { body: c.frame, force: up, point: c.at(), moment: DVec3::ZERO };
    let hand = c.world.add_external_row(&[side], ExternalKind::Bounded { cap: pull, slope: 0.0, rate: 0.0 }).unwrap();
    let release = steps(10.0);
    for s in 0..release {
        let cap = pull * (1.0 - f64::from(s) / f64::from(release));
        assert!(c.world.set_external_row(hand, ExternalKind::Bounded { cap, slope: 0.0, rate: 0.0 }));
        c.step(&plane);
    }
    assert!(c.world.remove_external_row(hand));
    for _ in 0..steps(20.0) {
        c.step(&plane);
    }
    let start = c.at();
    for _ in 0..steps(60.0) {
        c.step(&plane);
    }
    let drift = (c.at() - start).dot(up);
    let most = strength(&c, &plane);
    let held: f64 = c.tracks.iter().flat_map(|t| t.forces()).map(|f| f[0].value()).sum();
    eprintln!("drift {:.5} mm; held {held:.0} N of {pull:.0} N, strength {most:.0} N", drift * 1e3);
    assert!(most > pull, "{most} cannot hold {pull}");
    assert!(drift.abs() < 0.5e-3, "drift {drift}");
    assert!((held.abs() - pull).abs() < 0.01 * pull, "held {held} against {pull}");
}
