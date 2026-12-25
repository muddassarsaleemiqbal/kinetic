//! Walking in the world: level ground and slopes.

use kn_math::{DQuat, DVec3};
use kn_person_body::{Build, Layout, Segment};
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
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
    /// The farthest a corner of a foot's box went through a face of the ground, a riser's or a block's, m.
    pub(crate) clip: f64,
}

/// Walks the standing person at `speed` over `ground` for `seconds`.
pub(crate) fn walk(
    world: &mut kn_physics::World,
    person: &mut Person,
    speed: f64,
    seconds: f64,
    ground: &impl Fn(f64, f64) -> f64,
) -> Walked {
    walk_on(world, person, speed, seconds, (ground, ground), None).0
}

/// [`walk`] over `ground` with the pelvis's height measured over `under`, and with the drag of soil `soil` underfoot
/// ([`Person::drag_underfoot`]); and the drag's impulse, N·s.
pub(crate) fn walk_on(
    world: &mut kn_physics::World,
    person: &mut Person,
    speed: f64,
    seconds: f64,
    (ground, under): (&impl Fn(f64, f64) -> f64, &impl Fn(f64, f64) -> f64),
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
    let mut clip = 0.0_f64;
    let feet = [Segment::FootLeft, Segment::FootRight].map(|s| person.body(s).expect("foot"));
    let box_half = match person.layout().segment(Segment::FootLeft).expect("foot").shape {
        kn_geom::Shape::Box { half_extents } => half_extents,
        _ => DVec3::ZERO,
    };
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
        let at = world.pose(pelvis).expect("pose").position;
        lowest = lowest.min((at.y - under(at.x, at.z)) / height);
        for f in feet {
            let pose = world.pose(f).expect("pose");
            for corner in 0..8 {
                let sign = |bit: u32| if corner & bit == 0 { -1.0 } else { 1.0 };
                let p = pose.transform_point(box_half * DVec3::new(sign(1), sign(2), sign(4)));
                clip = clip.max(through_face(ground, p));
            }
        }
    }
    let end = person.centre_of_mass(world).0;
    let walked = Walked {
        footfalls: person.footfalls(),
        distance: end.x - start.x,
        lowest,
        speed: (end.x - half.x) / (seconds - f64::from(n / 2) * dt),
        clip,
    };
    (walked, impulse)
}

/// How far point `p` lies through a face of the ground, m: for a point more than [`GIVE`] under the ground's top
/// (deeper than a contact gives on a top: 13 mm at a sole's corner walking on the level), its distance along ±x back
/// to where the ground lies no more than [`GIVE`] over it, read 1 mm at a time up to 5 cm; none otherwise.
fn through_face(ground: &impl Fn(f64, f64) -> f64, p: DVec3) -> f64 {
    if ground(p.x, p.z) - p.y <= GIVE {
        return 0.0;
    }
    let out = |d: &f64| ground(p.x - d, p.z) <= p.y + GIVE || ground(p.x + d, p.z) <= p.y + GIVE;
    (1..=50).map(|k| 1e-3 * f64::from(k)).find(out).unwrap_or(0.05)
}

/// How far under a ground's top a point may lie before it counts as through a face, m.
const GIVE: f64 = 0.02;

/// Walking on level concrete from standing for 8 s at 0.5, 1.0 and 1.3 m/s: steady steps, the pelvis never below
/// 0.85 of its standing height; the speed over the last half within 10 % of the command up to 1.0 m/s, and within 5 %
/// at 1.3 m/s, the cadence set by the walk's own pace (`docs/decisions.md` §503; measured 1.26 m/s, §428's 1.17).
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
            assert!((w.speed - speed).abs() < 0.05 * speed, "{}", w.speed);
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

/// Walks the standing person at `speed` m/s for `seconds` over a slope of `deg` degrees along +x (uphill for positive).
fn on_slope(deg: f64, speed: f64, seconds: f64) -> Walked {
    let a = deg.to_radians();
    let (mut world, mut person) = standing_on(DVec3::new(-a.sin(), a.cos(), 0.0));
    stand(&mut world, &mut person, 240);
    let ground = move |x: f64, _z: f64| x * a.tan();
    let w = walk(&mut world, &mut person, speed, seconds, &ground);
    eprintln!(
        "{deg}° at {speed} m/s: footfalls {}, distance {:.2} m, speed {:.2} m/s, pelvis down to {:.2}",
        w.footfalls, w.distance, w.speed, w.lowest
    );
    w
}

/// Walking at 1.0 m/s for 8 s down 10° and 5° slopes and up 5° (`docs/decisions.md` §428): the double support's
/// combined centre of pressure (the trailing leg's push-off), the slope's pull in the capture point's law, and the
/// step's length following the capture point; down, the stance knee's yielding (§800). The speed over the last half above
/// 0.8 m/s, down 0.75, where the longer swing slows the walk, and the pelvis never below 0.8 of its standing height
/// over the ground under it. Measured: −10° 0.79 m/s, pelvis 0.93; −5° 0.78, 0.93; +5° 0.87, 0.82.
#[test]
fn walks_on_slopes() {
    for deg in [-10.0_f64, -5.0, 5.0] {
        let w = on_slope(deg, 1.0, 8.0);
        let least = if deg < 0.0 { 0.75 } else { 0.8 };
        assert!(w.lowest > 0.8 && w.speed > least, "{deg}°");
    }
}

/// Walking at 1.0 m/s up 10°, the stance knee lifting the hip over the line to the next footfall and the pelvis leaning
/// forward (`docs/decisions.md` §441, §960): the speed over the last half above 0.65 m/s and the pelvis never below 0.75 of its
/// standing height over the ground under it. Measured 0.70 m/s, the pelvis down to 0.77.
#[test]
fn walks_up_10_degrees() {
    let w = on_slope(10.0, 1.0, 8.0);
    assert!(w.lowest > 0.75 && w.speed > 0.65);
}

/// Asked for a stroll and less up slopes to 1 in 4 (`docs/decisions.md` §964): the body stays up. It goes faster than asked, for no walk here
/// is slower than about 0.4 m/s.
#[test]
fn walks_slowly_uphill() {
    for (deg, speed) in [(8.5, 0.27), (10.0, 0.21), (11.3, 0.37), (14.0, 0.3)] {
        let w = on_slope(deg, speed, 9.0);
        assert!(
            w.lowest > 0.75 && w.speed > speed && w.speed < 0.75,
            "{deg}° at {speed} m/s: {} {}",
            w.lowest,
            w.speed
        );
    }
}

/// From level ground onto slopes of 1 in 10 to 1 in 4.5 down, at 0.5 to 1.1 m/s, 4.5 m down each (`docs/decisions.md`
/// §800): the stance knee lets the hip down in time for the front foot, and the body stays up.
#[test]
fn walks_down_from_level_ground() {
    for (speed, grade, lead) in [(0.6, 0.1, 1.2), (0.7, 0.2, 1.0), (1.1, 0.2, 1.4), (0.9, 0.22, 1.3)] {
        let mut world = World::new(Settings::default());
        let layout = Layout::standing(Build::REFERENCE);
        let mut person = Person::spawn(&mut world, layout, Pose::at(DVec3::ZERO), DVec3::Y, 1).expect("spawn");
        let sole = person.ankles(&world).expect("ankles").y - person.sole_plan().ankle.value();
        let height = move |x: f64, _: f64| sole - grade * (x - lead).clamp(0.0, 8.0);
        for (from, to) in [(-3.0, lead), (lead, lead + 8.0)] {
            let (a, b) = (DVec3::new(from, height(from, 0.0), 0.0), DVec3::new(to, height(to, 0.0), 0.0));
            let normal = DVec3::new(a.y - b.y, b.x - a.x, 0.0).normalize();
            let slab = Shape::cuboid(DVec3::new((b - a).length(), 1.0, 10.0));
            let pose = Pose::new((a + b) * 0.5 - normal * 0.5, DQuat::from_rotation_arc(DVec3::Y, normal));
            let material = Material { friction: 0.7, ..Material::CONCRETE };
            world.add_body(&BodyDesc::fixed(slab, material, pose)).expect("slab");
        }
        stand(&mut world, &mut person, 240);
        let w = walk(&mut world, &mut person, speed, (lead + 4.5) / speed * 1.2 + 1.0, &height);
        let (c, _) = person.centre_of_mass(&world);
        eprintln!("{speed} m/s, 1 in {:.1}: {:.2} m on, pelvis down to {:.2}", 1.0 / grade, c.x - lead, w.lowest);
        assert!(w.lowest > 0.75 && c.x > lead + 4.0, "{speed} {grade}: {} {}", w.lowest, c.x - lead);
    }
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
        let flat = |_: f64, _: f64| 0.0;
        let (w, impulse) = walk_on(&mut world, &mut person, 1.0, 6.0, (&flat, &flat), Some(soil));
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

/// The same footprint with 25 kg in the hands is pressed by the two weights together, and costs as much more.
#[test]
fn a_load_presses_the_footprints_deeper() {
    use crate::ground::{Underfoot, walking_drag};
    let snow = Underfoot::Soil(&kn_terrain_soil::SoilKind::Snow.params().sinkage);
    let load = 25.0;
    let drag = |carries: bool| {
        let (mut world, mut person) = standing_on(DVec3::Y);
        stand(&mut world, &mut person, 240);
        let _ = walk(&mut world, &mut person, 1.0, 2.0, &|_, _| 0.0);
        if carries {
            let crate_ = person.body(Segment::HandLeft).expect("hand");
            person.carry(Some((crate_, kn_units::Kilograms::new(load))));
        }
        person.drag_underfoot(&mut world, snow, DVec3::X).value()
    };
    let more = drag(true) / drag(false);
    let layout = Layout::standing(Build::REFERENCE);
    let sole = kn_person_balance::sole::BootSole::of(&layout);
    let alone = layout.build.mass().value();
    let print = |m: f64| walking_drag(&sole, snow, m * kn_person_balance::lipm::G, kn_units::Meters::new(0.7)).value();
    let want = print(alone + load) / print(alone);
    println!("{more:.4} times the drag, {want:.4} by the law");
    assert!(want > 1.1 && (more - want).abs() < 1e-9);
}

/// Walking 8 s in snow the boot sinks 0.22 m into: the footprints' work drags at the walk with 90 to 140 N, a seventh of
/// the body's weight, and the body leans into it (`docs/decisions.md` §586; §497: every walker fell about 2 s in).
#[test]
fn walks_in_snow() {
    let snow = &kn_terrain_soil::SoilKind::Snow.params().sinkage;
    for speed in [0.5, 0.8, 1.0, 1.3] {
        let (mut world, mut person) = standing_on(DVec3::Y);
        stand(&mut world, &mut person, 240);
        let flat = |_: f64, _: f64| 0.0;
        let soil = Some(crate::ground::Underfoot::Soil(snow));
        let (w, impulse) = walk_on(&mut world, &mut person, speed, 8.0, (&flat, &flat), soil);
        eprintln!(
            "{speed} m/s in snow: drag {:.0} N, {:.2} m/s, {} footfalls, pelvis down to {:.2}",
            impulse / 8.0,
            w.speed,
            w.footfalls,
            w.lowest
        );
        assert!(w.lowest > 0.85 && w.speed > 0.8 * speed && impulse / 8.0 > 60.0, "{speed} m/s");
    }
}

/// What a walk of [`along`] does on its way: goes on along x, is told to stop after 4 s, or turns after 3 s and again after 6 s, by so many
/// degrees from x toward z each time.
#[derive(Clone, Copy, Debug)]
enum Course {
    On,
    Stops,
    Turns(f64, f64),
}

/// How fast 8 s of walking at `speed` along x, or another `course`, get a person on along x over ground that rises `gx`
/// and `gz` m for each metre along x and z, set off standing on it, m/s; none if they fall.
fn along((gx, gz): (f64, f64), speed: f64, course: Course) -> Option<f64> {
    let mut world = World::new(Settings::default());
    let normal = DVec3::new(-gx, 1.0, -gz).normalize();
    let layout = Layout::standing(Build::REFERENCE);
    let mut person = Person::spawn(&mut world, layout, Pose::at(DVec3::ZERO), normal, 1).unwrap();
    let sole = person.ankles(&world).unwrap() - normal * super::layout_ankle(&person);
    let made = Material { friction: 0.7, ..Material::CONCRETE };
    let pose = Pose { position: sole - normal * 0.5, rotation: DQuat::from_rotation_arc(DVec3::Y, normal) };
    world.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::new(60.0, 1.0, 20.0)), made, pose)).unwrap();
    let ground = move |x: f64, z: f64| sole.y + (x - sole.x) * gx + (z - sole.z) * gz;
    for _ in 0..240 {
        let posture = person.standing_posture_on(&world, DVec3::X, &ground);
        person.hold(&mut world, &posture);
        world.step();
    }
    let from = person.centre_of_mass(&world).0.x;
    for k in 0..240 * 8 {
        let (faces, speed) = match course {
            Course::Stops if k > 240 * 4 => (0.0, 0.0),
            Course::Turns(first, _) if (240 * 3..240 * 6).contains(&k) => (first, speed),
            Course::Turns(first, second) if k >= 240 * 6 => (first + second, speed),
            _ => (0.0, speed),
        };
        let heading = DQuat::from_rotation_y(-f64::to_radians(faces)) * DVec3::X;
        let posture = person.walking_posture(&world, heading, MetersPerSecond::new(speed), &ground);
        person.hold(&mut world, &posture);
        world.step();
        let c = person.centre_of_mass(&world).0;
        if c.y - ground(c.x, c.z) < 0.7 {
            return None;
        }
    }
    Some((person.centre_of_mass(&world).0.x - from) / 8.0)
}

/// Runs [`along`] over each, side by side.
fn all_along<const N: usize>(runs: [((f64, f64), f64, Course); N]) -> Vec<((f64, f64), f64, Option<f64>)> {
    std::thread::scope(|all| {
        let runs = runs.map(|(grade, speed, course)| (grade, speed, all.spawn(move || along(grade, speed, course))));
        runs.into_iter().map(|(grade, speed, run)| (grade, speed, run.join().unwrap())).collect()
    })
}

/// Up and down ramps, slowly and fast, nobody falls, where they fell after 3 to 10 s at one speed and not at the next (§1219, §1220); and a slow
/// walk on the level stays slow.
#[test]
fn walks_along_ramps_at_any_speed() {
    let runs = [
        (0.0, 0.4),
        (0.05, 0.5),
        (0.05, 0.7),
        (0.05, 0.8),
        (0.08, 0.6),
        (0.13, 0.4),
        (0.13, 0.5),
        (0.17, 0.4),
        (0.17, 0.9),
        (-0.08, 1.1),
        (-0.1, 1.2),
        (-0.12, 1.3),
        (-0.18, 1.2),
    ];
    let gone = all_along(runs.map(|(grade, speed)| ((grade, 0.0), speed, Course::On)));
    assert!(gone.iter().all(|(_, _, v)| v.is_some()), "{gone:?}");
    assert!(gone[0].2.is_some_and(|v| v < 0.5), "{gone:?}");
}

/// Along the side of a slope nobody falls, where one walk in three or four did that set off with the downhill foot; nor does one who stops on a
/// slope, whichever way it runs (§1221), or at the most one of these six: of 480 stops on slopes to 14 % any way 25 to 31 still end on the ground,
/// whichever way the solver rounds (§1621).
#[test]
fn walks_along_the_side_of_a_slope_and_stops_on_it() {
    let walks =
        [((0.0, -0.12), 0.8), ((0.0, -0.17), 1.2), ((0.0, -0.02), 0.5), ((0.0, -0.13), 0.4), ((0.0, 0.15), 0.7)];
    let gone = all_along(walks.map(|(grade, speed)| (grade, speed, Course::On)));
    assert!(gone.iter().all(|(_, _, v)| v.is_some()), "{gone:?}");
    let stops = [
        ((-0.113, -0.025), 1.11),
        ((-0.138, -0.132), 0.81),
        ((0.079, -0.110), 1.02),
        ((-0.132, 0.001), 1.09),
        ((-0.12, -0.08), 0.6),
        ((0.1, 0.08), 0.9),
    ];
    let gone = all_along(stops.map(|(grade, speed)| (grade, speed, Course::Stops)));
    assert!(gone.iter().filter(|(_, _, v)| v.is_none()).count() <= 1, "{gone:?}");
}

/// Turning twice on a slope of up to 14 % one walk in four ended on the ground: all of these. One in twelve still does, so some of them may, but
/// not a half (§1222).
#[test]
fn turns_on_a_slope() {
    let walks = [
        ((-0.06, -0.05), 1.29, (-28.0, -26.0)),
        ((-0.07, 0.05), 1.1, (58.0, -36.0)),
        ((-0.07, -0.11), 0.79, (-21.0, 9.0)),
        ((0.06, 0.02), 1.0, (33.0, -40.0)),
        ((-0.07, 0.09), 0.93, (-69.0, 0.0)),
        ((-0.08, -0.05), 1.21, (-16.0, 37.0)),
        ((-0.07, -0.11), 0.73, (-28.0, 70.0)),
        ((-0.07, 0.12), 1.2, (6.0, 44.0)),
        ((0.12, -0.06), 0.43, (-68.0, 64.0)),
        ((-0.11, -0.04), 0.81, (-76.0, 9.0)),
        ((0.1, 0.0), 0.58, (-47.0, -52.0)),
        ((0.01, 0.03), 0.74, (-49.0, -16.0)),
    ];
    let gone = all_along(walks.map(|(grade, speed, (first, second))| (grade, speed, Course::Turns(first, second))));
    let fell = gone.iter().filter(|(_, _, v)| v.is_none()).count();
    assert!(fell < 6, "{fell} fell: {gone:?}");
}

/// As someone walks, the centre of mass's speed and what the body's angular momentum adds to it (`Person::spun`) make its
/// whole momentum about the point under that centre, summed here part by part; and the legs' swing makes that part of
/// it matter: over 5 cm/s.
#[test]
fn the_spin_and_the_speed_make_the_momentum_about_the_ground() {
    let (mut world, mut person) = standing_on(DVec3::Y);
    stand(&mut world, &mut person, 240);
    let level = |_: f64, _: f64| 0.0;
    let mut most = 0.0_f64;
    for k in 0..720 {
        let posture = person.walking_posture(&world, DVec3::X, MetersPerSecond::new(1.0), &level);
        person.hold(&mut world, &posture);
        world.step();
        if k % 24 != 0 {
            continue;
        }
        let (c, v) = person.centre_of_mass(&world);
        let under = DVec3::new(c.x, 0.0, c.z);
        let (mut about, mut mass) = (DVec3::ZERO, 0.0);
        for &body in &person.bodies {
            let (pose, m) = (world.pose(body).unwrap(), world.mass(body).unwrap());
            let (lin, ang) = world.velocity(body).unwrap();
            let own = m.inertia.map(|i| i.value());
            let turned = pose.rotation.inverse() * ang;
            about += (pose.position - under).cross(lin * m.mass.value())
                + pose.rotation * DVec3::new(own[0] * turned.x, own[1] * turned.y, own[2] * turned.z);
            mass += m.mass.value();
        }
        let whole = about.cross(DVec3::Y) / (mass * c.y);
        let spun = person.spun(&world, 0.0);
        let off = DVec3::new(v.x + spun.x - whole.x, 0.0, v.z + spun.z - whole.z).length();
        assert!(off < 1e-9, "{k}: {off} m/s");
        most = most.max(spun.length());
    }
    assert!(most > 0.05, "{most} m/s");
}
