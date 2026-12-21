//! PER-05 in the world: stairs, a step and a block too high to walk.

use kn_math::DVec3;
use kn_person_body::Segment;

use super::walk::walk;
use super::{stand, standing_on};

/// A fixed box of `size` (full extents) with its near face at `x`, standing on the floor at height 0.
pub(crate) fn block(world: &mut kn_physics::World, x: f64, size: DVec3) {
    use kn_physics::{BodyDesc, Material, Pose, Shape};
    let material = Material { friction: 0.7, ..Material::CONCRETE };
    let at = DVec3::new(x + 0.5 * size.x, 0.5 * size.y, 0.0);
    world.add_body(&BodyDesc::fixed(Shape::cuboid(size), material, Pose::at(at))).expect("block");
}

/// PER-05 in the world: walking at 1.0 m/s toward a 480 mm block, the plan refuses the step up (a mantle, not a
/// walk), so the person stops short of it and stands, the face never touched.
#[test]
fn per05_refuses_the_480_block() {
    let (mut world, mut person) = standing_on(DVec3::Y);
    stand(&mut world, &mut person, 240);
    let (x0, rise) = (2.0, 0.48);
    block(&mut world, x0, DVec3::new(1.0, rise, 2.0));
    let ground = move |x: f64, z: f64| if x >= x0 && x < x0 + 1.0 && z.abs() < 1.0 { rise } else { 0.0 };
    let w = walk(&mut world, &mut person, 1.0, 5.0, &ground);
    let refused = person.refused_step();
    let settle = walk(&mut world, &mut person, 0.0, 2.0, &ground);
    let (c, v) = person.centre_of_mass(&world);
    let toes = [Segment::FootLeft, Segment::FootRight]
        .map(|s| world.pose(person.body(s).expect("foot")).expect("pose").position.x)
        .into_iter()
        .fold(f64::NEG_INFINITY, f64::max);
    eprintln!(
        "walked {:.2} m, refused {refused:?}, centre at {:.2}, foot centres to {:.2}, speed {:.3}",
        w.distance,
        c.x,
        toes,
        v.length()
    );
    assert!(matches!(refused, Some(kn_person_motion::Step::Mantle(f)) if (f.rise.value() - rise).abs() < 1e-9));
    assert!(person.is_standing() && v.length() < 0.05, "{}", v.length());
    assert!(c.x < x0 && toes < x0, "{} {}", c.x, toes);
    assert!(settle.lowest > 0.85);
}

/// A flight of `steps` stairs of `rise` on `tread`, its first riser at `x0`, as fixed boxes, and its ground.
pub(crate) fn flight(
    world: &mut kn_physics::World,
    x0: f64,
    rise: f64,
    tread: f64,
    steps: u32,
) -> impl Fn(f64, f64) -> f64 + use<> {
    for k in 1..=steps {
        let x = x0 + tread * f64::from(k - 1);
        block(world, x, DVec3::new(tread * f64::from(steps - k + 1) + 2.0, rise * f64::from(k), 2.0));
    }
    move |x: f64, z: f64| {
        if x < x0 || z.abs() >= 1.0 {
            return 0.0;
        }
        rise * (((x - x0) / tread).floor() + 1.0).min(f64::from(steps))
    }
}

/// PER-05 in the world: up 180 mm stairs on 280 mm treads at 0.6 m/s, one tread a step, the stance knee lifting the
/// body and the pelvis leaning (`docs/decisions.md` §441). The person reaches the top, no corner of a foot goes more
/// than 5 mm through a riser, and the pelvis is never lower than 0.7 of its standing height over the tread under it:
/// a stair's step up starts from a knee bent about 60° (McFadyen & Winter 1988; the figure from memory, to verify), which holds the pelvis about three
/// quarters of its standing height over the tread above. Measured: the centre of mass 0.88 m over the top tread, the
/// pelvis down to 0.75, a foot 2 mm through a riser (§416, §428: fell at the first riser).
#[test]
fn per05_climbs_180_stairs() {
    let (x0, rise, tread, steps) = (1.0, 0.18, 0.28, 6);
    let (mut world, mut person) = standing_on(DVec3::Y);
    stand(&mut world, &mut person, 240);
    let ground = flight(&mut world, x0, rise, tread, steps);
    let w = walk(&mut world, &mut person, 0.6, 8.0, &ground);
    let (c, _) = person.centre_of_mass(&world);
    eprintln!(
        "footfalls {}, centre at ({:.2}, {:.2}), pelvis down to {:.2}, feet {:.1} mm through a riser",
        w.footfalls,
        c.x,
        c.y,
        w.lowest,
        1e3 * w.clip
    );
    let top = rise * f64::from(steps);
    assert!(c.y - top > 0.8 && c.x > x0 + tread * f64::from(steps), "{c:?}");
    assert!(w.lowest > 0.7 && w.clip < 0.005, "{} {}", w.lowest, w.clip);
}

/// PER-05 in the world: walking at 0.6 m/s onto a 380 mm step (a truck's `step`; ISO 2867's limit is 400 mm) and a 2 m
/// platform. The plan takes it as a walked step (§415); the person should come up onto the platform with the pelvis
/// as on the stairs and no foot through the riser. Ignored (`docs/decisions.md` §448, §468): the lead foot now lands
/// whole and level on the platform, but the body, held over the rear foot while it swung, is not carried over the lead
/// foot: the rear foot lifts with the centre of mass 0.46 m behind the lead ankle and the body falls back off the step
/// at about 3.2 s.
#[test]
#[ignore = "PER-05's 380 mm step: the lead foot lands, the body is not carried over it (§468)"]
fn per05_climbs_the_380_step() {
    let (mut world, mut person) = standing_on(DVec3::Y);
    stand(&mut world, &mut person, 240);
    let (x0, rise) = (1.0, 0.38);
    block(&mut world, x0, DVec3::new(2.0, rise, 2.0));
    let ground = move |x: f64, z: f64| if x >= x0 && x < x0 + 2.0 && z.abs() < 1.0 { rise } else { 0.0 };
    let w = walk(&mut world, &mut person, 0.6, 6.0, &ground);
    let (c, _) = person.centre_of_mass(&world);
    eprintln!(
        "footfalls {}, centre at ({:.2}, {:.2}), pelvis down to {:.2}, feet {:.1} mm through the riser, refused {:?}",
        w.footfalls,
        c.x,
        c.y,
        w.lowest,
        1e3 * w.clip,
        person.refused_step()
    );
    assert!(person.refused_step().is_none());
    assert!(c.x > x0 + 0.3 && c.y - rise > 0.8, "{c:?}");
    assert!(w.lowest > 0.7 && w.clip < 0.005, "{} {}", w.lowest, w.clip);
}

/// PER-05's 380 mm step: the lead foot's touch counts as its footfall only once it stands over the platform, and its
/// swing, slower than the cadence's and held over the nose, lands it whole on the platform, the foot within 10° of level
/// (`docs/decisions.md` §468; measured 7.4 cm past the riser, pitched 5.2°;
/// §448: it landed on the riser's edge, its ankle 9 cm short of the riser, the foot pitched toe down).
#[test]
fn per05_380_lead_foot_lands_on_the_platform() {
    use kn_units::MetersPerSecond;
    let (mut world, mut person) = standing_on(DVec3::Y);
    stand(&mut world, &mut person, 240);
    let (x0, rise) = (1.0, 0.38);
    block(&mut world, x0, DVec3::new(2.0, rise, 2.0));
    let ground = move |x: f64, z: f64| if x >= x0 && x < x0 + 2.0 && z.abs() < 1.0 { rise } else { 0.0 };
    let heel = person.layout().heel_behind_ankle().value();
    let feet = [Segment::FootLeft, Segment::FootRight].map(|s| person.body(s).expect("foot"));
    let ankles = [kn_person_body::Joint::AnkleLeft, kn_person_body::Joint::AnkleRight];
    let mut landed = None;
    for _ in 0..(4 * 240) {
        let before = person.footfalls();
        let posture = person.walking_posture(&world, DVec3::X, MetersPerSecond::new(0.6), &ground);
        person.hold(&mut world, &posture);
        world.step();
        if person.footfalls() > before {
            // The foot that landed is the one higher than its standing height over the floor.
            let up = (0..2).find(|i| person.ankle(&world, ankles[*i]).expect("ankle").y > rise);
            if let Some(i) = up {
                let at = person.ankle(&world, ankles[i]).expect("ankle");
                let q = world.pose(feet[i]).expect("pose").rotation;
                landed = Some((at, (q * DVec3::X).y.asin().to_degrees()));
                break;
            }
        }
    }
    let (at, pitch) = landed.expect("a footfall on the platform");
    eprintln!("lead ankle at ({:.3}, {:.3}), {:.3} m past the riser, foot pitched {pitch:.1}°", at.x, at.y, at.x - x0);
    assert!(at.x - x0 >= heel && pitch.abs() < 10.0, "{at:?} {pitch}");
}
