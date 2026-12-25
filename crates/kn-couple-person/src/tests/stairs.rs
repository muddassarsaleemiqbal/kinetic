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
    refuses(1.0);
    refuses(0.6);
}

/// Walks at `speed` toward a 480 mm block and checks the walk refused it and the person stands short of it.
fn refuses(speed: f64) {
    let (mut world, mut person) = standing_on(DVec3::Y);
    stand(&mut world, &mut person, 240);
    let (x0, rise) = (2.0, 0.48);
    block(&mut world, x0, DVec3::new(1.0, rise, 2.0));
    let ground = move |x: f64, z: f64| if x >= x0 && x < x0 + 1.0 && z.abs() < 1.0 { rise } else { 0.0 };
    let w = walk(&mut world, &mut person, speed, 5.0, &ground);
    let refused = person.refused_step();
    let settle = walk(&mut world, &mut person, 0.0, 3.0, &ground);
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
/// pelvis down to 0.75, a foot 2 mm through a riser (§416, §428: fell at the first riser). From 96 starts 86 or 87 climb so,
/// whichever way the solver rounds (§1387); of these eight two may not.
#[test]
fn per05_climbs_180_stairs() {
    let (rise, tread, steps) = (0.18, 0.28, 6);
    let climbs = [1.0, 0.9, 0.93, 0.96, 1.03, 1.06, 1.09, 1.12].map(|x0| {
        let (mut world, mut person) = standing_on(DVec3::Y);
        stand(&mut world, &mut person, 240);
        let ground = flight(&mut world, x0, rise, tread, steps);
        let w = walk(&mut world, &mut person, 0.6, 8.0, &ground);
        let (c, _) = person.centre_of_mass(&world);
        eprintln!(
            "from {x0} m: footfalls {}, centre at ({:.2}, {:.2}), pelvis down to {:.2}, feet {:.1} mm through a riser",
            w.footfalls,
            c.x,
            c.y,
            w.lowest,
            1e3 * w.clip
        );
        let up = c.y - rise * f64::from(steps) > 0.8 && c.x > x0 + tread * f64::from(steps);
        up && w.lowest > 0.7 && w.clip < 0.005
    });
    assert!(climbs.iter().filter(|c| **c).count() >= 6, "{climbs:?}");
}

/// The same flight met from other places and at other paces, and walked on from its top for 3 m: a walk at any pace
/// comes to stairs at a stair's pace, each foot's heel just over its nose, and the knee still bent from the last riser
/// straightens onto the landing (`docs/decisions.md` §585). Of 48 such climbs 46 stand at their end, 8 before; of these
/// eight at most one may fall, whichever a change elsewhere in the solver makes it.
#[test]
fn per05_walks_on_from_the_top_of_stairs() {
    let (rise, tread, steps) = (0.18, 0.28, 6);
    let mut fell = 0;
    let starts = [(0.4, 0.9), (0.5, 1.1), (0.6, 0.8), (0.6, 1.4), (0.8, 1.1), (1.0, 1.0), (1.2, 0.8), (1.2, 1.3)];
    for (speed, x0) in starts {
        let (mut world, mut person) = standing_on(DVec3::Y);
        stand(&mut world, &mut person, 240);
        let ground = flight(&mut world, x0, rise, tread, steps);
        block(&mut world, x0 + tread * 5.0, DVec3::new(9.0, rise * f64::from(steps), 2.0));
        let (end, mut seconds) = (x0 + tread * 6.0 + 3.0, 0.0);
        while person.centre_of_mass(&world).0.x < end && seconds < 24.0 {
            let _ = walk(&mut world, &mut person, speed, 0.5, &ground);
            seconds += 0.5;
        }
        let (c, _) = person.centre_of_mass(&world);
        eprintln!("{speed} m/s from {x0} m: at ({:.2}, {:.2}) after {seconds} s", c.x, c.y);
        fell += u32::from(c.x < end || c.y - rise * f64::from(steps) < 0.85);
    }
    assert!(fell <= 1, "{fell} of {} fell", starts.len());
}

/// PER-05 in the world: walking at 0.6 m/s onto a 380 mm step (a truck's `step`; ISO 2867's limit is 400 mm) and
/// a platform, the person comes up onto the platform with the pelvis as on the stairs and no foot through the riser: the
/// lead foot lands whole on the platform (§468) and the body is carried over it and up (`docs/decisions.md` §539).
#[test]
fn per05_climbs_the_380_step() {
    climbs(0.38, 1.0, 0.6, 8.0);
}

/// The same from other places and paces, either foot first: a 400 mm step at 0.6 m/s, 380 mm at 0.4 and at 0.8 m/s, and
/// 300 mm, a face just over a stair's (§539).
#[test]
fn per05_climbs_high_steps_at_other_paces() {
    for (rise, x0, speed, seconds) in
        [(0.4, 1.2, 0.6, 7.0), (0.38, 1.2, 0.4, 6.5), (0.38, 0.9, 0.8, 7.0), (0.3, 1.05, 0.6, 7.0)]
    {
        climbs(rise, x0, speed, seconds);
    }
}

/// A step no higher than a stair's, first met from more than a stride off, is not stretched for but come up to first (§1226).
#[test]
fn climbs_a_low_step_from_afar() {
    for (x0, speed) in [(0.9, 0.6), (0.9, 0.75), (0.92, 0.75)] {
        climbs(0.17, x0, speed, 8.0);
    }
}

/// Walks for `seconds` at `speed` onto a step `rise` high whose riser stands `x0` ahead, and checks the person came up
/// onto it and walked on.
fn climbs(rise: f64, x0: f64, speed: f64, seconds: f64) {
    let (mut world, mut person) = standing_on(DVec3::Y);
    stand(&mut world, &mut person, 240);
    block(&mut world, x0, DVec3::new(6.0, rise, 2.0));
    let ground = move |x: f64, z: f64| if x >= x0 && x < x0 + 6.0 && z.abs() < 1.0 { rise } else { 0.0 };
    let w = walk(&mut world, &mut person, speed, seconds, &ground);
    let (c, _) = person.centre_of_mass(&world);
    eprintln!(
        "{rise} m at {speed} m/s from {x0} m: centre at ({:.2}, {:.2}), pelvis down to {:.2}, feet {:.1} mm \
         through the riser, refused {:?}",
        c.x,
        c.y,
        w.lowest,
        1e3 * w.clip,
        person.refused_step()
    );
    assert!(person.refused_step().is_none());
    assert!(c.x >= x0 + 0.5 && c.y - rise > 0.8, "{c:?}");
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

/// Walks at `speed` from level ground down `steps` risers of `rise` on treads of `tread`, the first edge at `x0`, and on
/// at the bottom: the person ends up standing on their feet, a metre and more past the last edge, the pelvis never low.
fn goes_down((rise, tread, steps): (f64, f64, u32), speed: f64, x0: f64) {
    use kn_person_body::{Build, Layout};
    use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
    let mut world = World::new(Settings::default());
    let layout = Layout::standing(Build::REFERENCE);
    let mut person = crate::Person::spawn(&mut world, layout, Pose::at(DVec3::ZERO), DVec3::Y, 1).expect("spawn");
    let sole = person.ankles(&world).expect("ankles").y - person.sole_plan().ankle.value();
    let material = Material { friction: 0.7, ..Material::CONCRETE };
    for k in 0..=steps {
        let (from, y) = (x0 + tread * f64::from(k) - tread, sole - rise * f64::from(k));
        let (from, to) = (if k == 0 { -3.0 } else { from }, if k == steps { 30.0 } else { x0 + tread * f64::from(k) });
        let at = Pose::at(DVec3::new(0.5 * (from + to), y - 0.5, 0.0));
        world.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::new(to - from, 1.0, 10.0)), material, at)).expect("tread");
    }
    let ground = move |x: f64, _: f64| sole - rise * (((x - x0) / tread).floor() + 1.0).clamp(0.0, f64::from(steps));
    stand(&mut world, &mut person, 240);
    let end = x0 + tread * f64::from(steps);
    let seconds = (x0 + 1.5) / speed * 1.5 + 1.0 + tread * f64::from(steps) / 0.3;
    let w = walk(&mut world, &mut person, speed, seconds, &ground);
    let (c, _) = person.centre_of_mass(&world);
    eprintln!("{steps} of {rise} on {tread} at {speed}: {:.2} m past, pelvis down to {:.2}", c.x - end, w.lowest);
    assert!(c.x > end + 1.0 && w.lowest > 0.7, "{rise} {tread} {steps}: {} {}", c.x - end, w.lowest);
}

/// Down a flight of seven, 170 mm on 290 mm, at two paces (`docs/decisions.md` §801); the second from 1.35 m off, the one distance of 24 from which they still
/// fall, until §1226.
#[test]
fn walks_down_stairs() {
    goes_down((0.17, 0.29, 7), 0.5, 1.2);
    goes_down((0.17, 0.29, 7), 0.65, 1.3);
}

/// Down a steeper and a gentler flight, at a pace the stairs slow (§801).
#[test]
fn walks_down_other_stairs() {
    goes_down((0.185, 0.27, 5), 0.8, 1.3);
    goes_down((0.15, 0.32, 5), 1.0, 1.1);
}

/// Down a kerb and down two low, wide steps, walking on (§801).
#[test]
fn walks_down_kerbs() {
    goes_down((0.12, 1.0, 1), 0.9, 1.2);
    goes_down((0.15, 1.0, 1), 0.6, 1.4);
    goes_down((0.13, 0.75, 2), 0.7, 1.3);
}
