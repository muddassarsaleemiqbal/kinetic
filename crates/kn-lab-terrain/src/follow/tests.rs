//! The camera's subject and how it is carried (#121).

use kn_math::DVec3;
use kn_stress::terrain::TerrainKind;
use kn_stress::terrain::benches::{Bench, Wetness};

use super::{FRAME, carried, eye, next, subjects};

#[test]
fn the_machines_are_the_heavy_bodies() {
    // A 2 t vehicle body among its 30 kg wheels, twice; and none.
    let bodies = [(1, 2_000.0), (2, 30.0), (3, 30.0), (4, 2_000.0), (5, 30.0)];
    assert_eq!(subjects(&bodies), vec![1, 4]);
    assert!(subjects::<u32>(&[]).is_empty());
    assert!(subjects(&[(1, 0.0)]).is_empty());
}

#[test]
fn t3s_one_machine_is_its_dozer() {
    let site = Bench::Monster(TerrainKind::Dozer, 1).build(Wetness::Moist);
    let world = &site.world;
    let bodies: Vec<_> = world
        .bodies()
        .filter_map(|b| {
            let (shape, m) = (world.shape(b)?, world.material(b)?);
            (shape.volume().value() < 1e6).then_some((b, shape.volume().value() * m.density.value()))
        })
        .collect();
    let found = subjects(&bodies);
    assert_eq!(found.len(), 1, "{bodies:?}");
    let mass = bodies.iter().find(|b| b.0 == found[0]).unwrap().1;
    assert!((mass - 40_000.0).abs() < 1.0, "the dozer's hull is 40 t, not {mass}");
}

#[test]
fn f_steps_through_the_machines_and_back_to_free() {
    let mut on = None;
    let mut seen = Vec::new();
    for _ in 0..4 {
        on = next(on, 3);
        seen.push(on);
    }
    assert_eq!(seen, vec![Some(0), Some(1), Some(2), None]);
    assert_eq!(next(None, 0), None);
}

#[test]
fn the_camera_keeps_its_place_by_the_dozer_out_40_m_and_back() {
    // T3's dozer pushes its heap 40 m east and comes back (`kn_stress::terrain::dozer`); the camera, carried each
    // frame by what the dozer moved, stays where it was framed from, however far that is.
    let start = DVec3::new(0.0, 1.0, 0.0);
    let mut camera = eye(start, FRAME);
    let mut last = Some(start);
    let path = (0..=400)
        .map(|i| f64::from(u16::try_from(i).unwrap()) * 0.1)
        .chain((0..=400).rev().map(|i| f64::from(u16::try_from(i).unwrap()) * 0.1));
    for x in path {
        let now = start + DVec3::new(x, 0.02 * x.sin(), 0.0);
        camera = carried(camera, last, Some(now));
        last = Some(now);
        let off = camera - now;
        assert!((off - (eye(DVec3::ZERO, FRAME))).length() < 1e-3, "offset {off} at {x} m");
    }
    // Nothing followed: it stays.
    assert_eq!(carried(camera, last, None), camera);
    assert_eq!(carried(camera, None, Some(DVec3::ONE)), camera);
}
