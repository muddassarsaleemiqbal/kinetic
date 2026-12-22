//! What lies on a body's surface ([`crate::Film`]) in the world.

use kn_math::{DQuat, DVec3};

use super::sixtieth;
use crate::{BodyDesc, BodyId, Film, Material, Pose, Settings, Shape, World};

/// A steel bed tilted by `angle` with a crate of `material` lying on it.
fn bed(angle: f64, material: Material) -> (World, BodyId, BodyId) {
    let mut w = World::new(Settings::default());
    let turn = DQuat::from_rotation_z(-angle);
    let size = DVec3::new(20.0, 0.2, 2.0);
    let bed = w.add_body(&BodyDesc::fixed(Shape::cuboid(size), Material::STEEL, Pose::new(DVec3::ZERO, turn))).unwrap();
    let at = Pose::new(turn * DVec3::new(-8.0, 0.35, 0.0), turn);
    let load = w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.5)), material, at)).unwrap();
    (w, bed, load)
}

/// A crate holds on a tilted bed until its tangent passes the friction the film leaves, a little either side of it, for
/// each material under each film.
#[test]
fn a_crate_slides_where_its_film_says() {
    for material in [Material::STEEL, Material::WOOD, Material::RUBBER] {
        for film in [Film::DRY, Film::WET, Film::GREASED, Film::ICED] {
            let mu = kn_body::friction((&Material::STEEL, &film), (&material, &Film::DRY));
            for (share, slides) in [(0.9, false), (1.4, true)] {
                let (mut w, bed, load) = bed(kn_math::det::atan2(mu * share, 1.0), material);
                assert!(w.set_film(bed, film));
                let from = w.pose(load).unwrap().position;
                for _ in 0..120 {
                    sixtieth(&mut w);
                }
                let far = (w.pose(load).unwrap().position - from).length();
                // Two seconds at `g (sin a − μ cos a)`.
                let angle = kn_math::det::atan2(mu * share, 1.0);
                let want = 0.5 * 9.80665 * (kn_math::det::sin(angle) - mu * kn_math::det::cos(angle)) * 4.0;
                let want = if slides { want } else { 0.0 };
                assert!((far - want).abs() < 0.02 * want + 1e-3, "{film:?} at {share}: {far} for {want}");
            }
        }
    }
}

/// A crate asleep on a dry slope wakes and slides as the slope ices over; removed bodies and shares past 1 are refused.
#[test]
fn a_sleeping_crate_goes_as_its_bed_ices() {
    let (mut w, bed, load) = bed(0.15, Material::STEEL);
    for _ in 0..180 {
        sixtieth(&mut w);
    }
    assert_eq!(w.counts().1, 0, "still awake");
    let from = w.pose(load).unwrap().position;
    assert!(w.set_film(bed, Film::ICED) && w.film(bed) == Some(Film::ICED));
    for _ in 0..60 {
        sixtieth(&mut w);
    }
    assert!((w.pose(load).unwrap().position - from).length() > 0.4);
    assert!(!w.set_film(bed, Film { wet: 1.5, ..Film::DRY }));
    w.remove_body(load);
    assert!(!w.set_film(load, Film::WET) && w.film(load).is_none());
}
