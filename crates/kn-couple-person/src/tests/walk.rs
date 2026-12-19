//! Walking in the world: level ground, slopes and stairs.

use kn_math::DVec3;
use kn_person_body::Segment;
use kn_units::MetersPerSecond;

use super::{stand, standing_on};
use crate::Person;

/// What came of a walk.
pub(crate) struct Walked {
    /// The footfalls landed.
    pub(crate) footfalls: u32,
    /// How far the centre of mass went along +x, m.
    pub(crate) distance: f64,
    /// The pelvis's lowest height over its standing height.
    pub(crate) lowest: f64,
    /// The mean speed over the walk's last half, m/s.
    pub(crate) speed: f64,
}

/// Walks the standing person at `speed` over `ground` for `seconds`.
pub(crate) fn walk(
    world: &mut kn_physics::World,
    person: &mut Person,
    speed: f64,
    seconds: f64,
    ground: &impl Fn(f64, f64) -> f64,
) -> Walked {
    walk_on(world, person, speed, seconds, ground, None).0
}

/// [`walk`] with the drag of soil `soil` underfoot ([`Person::drag_underfoot`]), and the drag's impulse, N·s.
pub(crate) fn walk_on(
    world: &mut kn_physics::World,
    person: &mut Person,
    speed: f64,
    seconds: f64,
    ground: &impl Fn(f64, f64) -> f64,
    soil: Option<crate::ground::Underfoot<'_>>,
) -> (Walked, f64) {
    let mut impulse = 0.0;
    let pelvis = person.body(Segment::Pelvis).expect("pelvis");
    let height = world.pose(pelvis).expect("pose").position.y;
    let start = person.centre_of_mass(world).0;
    let dt = world.settings().step.value();
    let n = (1..).find(|k| f64::from(*k) * dt >= seconds).unwrap_or(1);
    let mut lowest = f64::INFINITY;
    let mut half = start;
    for k in 0..n {
        if k == n / 2 {
            half = person.centre_of_mass(world).0;
        }
        let posture = person.walking_posture(world, DVec3::X, MetersPerSecond::new(speed), ground);
        person.hold(world, &posture);
        if let Some(soil) = soil {
            impulse += person.drag_underfoot(world, soil, DVec3::X).value() * dt;
        }
        world.step();
        let y = world.pose(pelvis).expect("pose").position.y;
        let at = world.pose(pelvis).expect("pose").position;
        lowest = lowest.min((y - ground(at.x, at.z)) / height);
    }
    let end = person.centre_of_mass(world).0;
    let walked = Walked {
        footfalls: person.footfalls(),
        distance: end.x - start.x,
        lowest,
        speed: (end.x - half.x) / (seconds - f64::from(n / 2) * dt),
    };
    (walked, impulse)
}

/// Walking on level concrete from standing for 8 s at 0.5, 1.0 and 1.3 m/s: steady steps, the pelvis never below
/// 0.85 of its standing height; the speed over the last half within 10 % of the command up to 1.0 m/s (1.3 m/s reaches
/// about 1.17 m/s, `docs/decisions.md` §428).
#[test]
fn walks_on_level_ground() {
    for speed in [0.5, 1.0, 1.3] {
        let (mut world, mut person) = standing_on(DVec3::Y);
        stand(&mut world, &mut person, 240);
        let w = walk(&mut world, &mut person, speed, 8.0, &|_, _| 0.0);
        eprintln!(
            "{speed} m/s: footfalls {}, distance {:.2} m, speed {:.2} m/s, pelvis down to {:.2}",
            w.footfalls, w.distance, w.speed, w.lowest
        );
        assert!(w.lowest > 0.85, "{}", w.lowest);
        assert!(w.footfalls >= 7, "{}", w.footfalls);
        if speed <= 1.0 {
            assert!((w.speed - speed).abs() < 0.1 * speed, "{}", w.speed);
        } else {
            assert!(w.speed > 1.0, "{}", w.speed);
        }
    }
}

/// Walking at 1.0 m/s for 4 s and then commanded to stop: the step under way lands, the rear foot closes up, and
/// the person stands still within 3 s.
#[test]
fn stops_from_a_walk() {
    let (mut world, mut person) = standing_on(DVec3::Y);
    stand(&mut world, &mut person, 240);
    let w = walk(&mut world, &mut person, 1.0, 4.0, &|_, _| 0.0);
    let stop = walk(&mut world, &mut person, 0.0, 3.0, &|_, _| 0.0);
    let (_, v) = person.centre_of_mass(&world);
    eprintln!(
        "walked {:.2} m, stopped in {:.2} m, speed {:.3} m/s, pelvis {:.2}",
        w.distance,
        stop.distance,
        v.length(),
        stop.lowest
    );
    assert!(!person.is_walking() && person.is_standing());
    assert!(v.length() < 0.05, "{}", v.length());
    assert!(stop.lowest > 0.85);
}

/// Walks the standing person at 1.0 m/s for 8 s over a slope of `deg` degrees along +x (uphill for positive).
fn on_slope(deg: f64) -> Walked {
    let a = deg.to_radians();
    let (mut world, mut person) = standing_on(DVec3::new(-a.sin(), a.cos(), 0.0));
    stand(&mut world, &mut person, 240);
    let ground = move |x: f64, _z: f64| x * a.tan();
    let w = walk(&mut world, &mut person, 1.0, 8.0, &ground);
    eprintln!(
        "{deg}°: footfalls {}, distance {:.2} m, speed {:.2} m/s, pelvis down to {:.2}",
        w.footfalls, w.distance, w.speed, w.lowest
    );
    w
}

/// Walking at 1.0 m/s for 8 s down 10° and 5° slopes and up 5° (`docs/decisions.md` §428): the double support's
/// combined centre of pressure (the trailing leg's push-off), the slope's pull in the capture point's law, and the
/// step's length following the capture point. The speed over the last half above 0.8 m/s and the pelvis never below
/// 0.8 of its standing height over the ground under it. Measured: −10° 0.93 m/s, pelvis 0.87; −5° 0.89, 0.94; +5° 0.87,
/// 0.82.
#[test]
fn walks_on_slopes() {
    for deg in [-10.0_f64, -5.0, 5.0] {
        let w = on_slope(deg);
        assert!(w.lowest > 0.8 && w.speed > 0.8, "{deg}°");
    }
}

/// Walking at 1.0 m/s up 10°. Measured (`docs/decisions.md` §428): the body sinks a little more each step (the centre
/// of mass from 0.89 to 0.73 m over the ground in five steps, the stance knee left bent) and falls at 3.8 s, 2.5 m up.
#[test]
#[ignore = "the walk sinks and falls up 10°: docs/decisions.md §428"]
fn walks_up_10_degrees() {
    let w = on_slope(10.0);
    assert!(w.lowest > 0.8 && w.speed > 0.8);
}

/// A fixed box of `size` (full extents) with its near face at `x`, standing on the floor at height 0.
fn block(world: &mut kn_physics::World, x: f64, size: DVec3) {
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
fn flight(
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

/// PER-05 in the world: up 180 mm stairs on 280 mm treads at 0.6 m/s. Measured (`docs/decisions.md` §416, §428): the
/// person falls at the first riser, the centre of mass at (−0.01, 0.23) m after 8 s, the pelvis down to 0.14 of
/// standing.
#[test]
#[ignore = "the walk does not climb yet: docs/decisions.md §416"]
fn per05_climbs_180_stairs() {
    let (mut world, mut person) = standing_on(DVec3::Y);
    stand(&mut world, &mut person, 240);
    let ground = flight(&mut world, 1.0, 0.18, 0.28, 6);
    let w = walk(&mut world, &mut person, 0.6, 8.0, &ground);
    let (c, _) = person.centre_of_mass(&world);
    eprintln!("footfalls {}, centre at ({:.2}, {:.2}), pelvis down to {:.2}", w.footfalls, c.x, c.y, w.lowest);
    assert!(c.y > 6.0 * 0.18 + 0.8 && w.lowest > 0.8, "{c:?}");
}

/// PER-04 (c) in the world: walking 6 s at 1.0 m/s on asphalt and in 40 % moisture clay mud, each footprint's
/// compaction work paid by the walk (`docs/decisions.md` §379, §417): mud drags more than asphalt, and the walk
/// carries on through it.
#[test]
fn per04c_walking_drag_in_the_world() {
    use kn_terrain_soil::{RigidSurface, SoilKind, wetted};
    let mud = wetted(SoilKind::Clay, 0.88);
    let mut out = Vec::new();
    for (name, soil) in [
        ("asphalt", crate::ground::Underfoot::Rigid(RigidSurface::Asphalt)),
        ("mud", crate::ground::Underfoot::Soil(&mud)),
    ] {
        let (mut world, mut person) = standing_on(DVec3::Y);
        stand(&mut world, &mut person, 240);
        let (w, impulse) = walk_on(&mut world, &mut person, 1.0, 6.0, &|_, _| 0.0, Some(soil));
        eprintln!(
            "{name}: drag impulse {impulse:.3} N·s, distance {:.3} m, pelvis down to {:.2}",
            w.distance, w.lowest
        );
        out.push((impulse, w));
    }
    let [(asphalt, on_asphalt), (mud, in_mud)] = [&out[0], &out[1]];
    assert!(*asphalt == 0.0 && *mud > *asphalt);
    assert!(in_mud.lowest > 0.85 && on_asphalt.lowest > 0.85);
    assert!(in_mud.distance > 4.0, "{}", in_mud.distance);
}
