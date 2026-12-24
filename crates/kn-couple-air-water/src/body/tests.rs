//! A body in the air: its terminal speed, and a light plate a stiff wind would throw past its speed if the damping
//! were explicit.

use kn_aero_surface::{Prism, Section, Shape as Skin, Wing};
use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyDesc, Compliance, JointDesc, JointKind, Material, Pose, Settings, Shape, World};
use kn_units::{
    KilogramsPerCubicMeter, Meters, MetersPerSecond, NewtonSecondsPerMeter, NewtonsPerMeter, PascalSeconds,
};

use crate::{AeroBody, Jet, Medium, Mounted};

/// Still sea-level air, or wind `wind` (ISO 2533: 1.225 kg/m³, 1.789e-5 Pa·s, 340.3 m/s).
fn air(wind: DVec3) -> Medium {
    Medium {
        wind,
        density: KilogramsPerCubicMeter::new(1.225),
        viscosity: PascalSeconds::new(1.789e-5),
        sound: MetersPerSecond::new(340.3),
    }
}

/// A world with `gravity` holding one box of `size` and `density`, the same box as its skin: the world and the body.
fn boxed(gravity: DVec3, size: DVec3, density: f64) -> (World, AeroBody) {
    let mut world = World::new(Settings { gravity, ..Settings::default() });
    let material = Material { density: KilogramsPerCubicMeter::new(density), ..Material::WOOD };
    let desc = BodyDesc::dynamic(Shape::cuboid(size), material, Pose::new(DVec3::Y * 1_000.0, DQuat::IDENTITY));
    let body = world.add_body(&desc).unwrap();
    (world, AeroBody::new(body, Skin::cuboid(size, Meters::new(0.0)), Vec::new()))
}

/// A sharp 1 m cube of 30 kg dropped from rest falls ever faster toward its terminal speed and never past it, and
/// holds it: by hand `m g = ½ ρ V² C_D(V)` with the panels' `C_D = 0.80 + 0.25 + 4 C_f(Re)` = 1.0620, so 21.2704 m/s,
/// reached to 0.1 % in 15 s.
#[test]
fn a_falling_cube_reaches_its_terminal_speed() {
    let (mut world, mut cube) = boxed(DVec3::new(0.0, -9.81, 0.0), DVec3::ONE, 30.0);
    let medium = air(DVec3::ZERO);
    let mut last = 0.0;
    for _ in 0..(240 * 15) {
        assert!(cube.load(&mut world, &medium));
        world.step();
        let fall = -world.velocity(cube.body).unwrap().0.y;
        assert!(fall >= last - 1e-9 && fall <= 21.2705, "{fall} after {last}");
        last = fall;
    }
    assert!((last / 21.2704 - 1.0).abs() < 1e-3, "terminal {last}");
}

/// A 20 g plate, 1 m × 0.5 m broadside to a 20 m/s wind: its drag's slope `c = dF/dV` = 14.30 N·s/m gives
/// `c h / m` = 2.98, past explicit Euler's 2, which would throw it to 29.8 m/s in one step. Taken implicitly its first
/// step is `h F / (m + h c)` = 7.488 m/s by hand (`F` = 143.03 N), and it then gains on the wind every step without
/// ever passing it, within 1 % of it in 2 s.
#[test]
fn a_light_plate_in_a_stiff_wind_never_passes_the_wind() {
    let (mut world, mut plate) = boxed(DVec3::ZERO, DVec3::new(0.02, 1.0, 0.5), 2.0);
    let medium = air(DVec3::X * 20.0);
    let mut last = 0.0;
    for step in 0..480 {
        assert!(plate.load(&mut world, &medium));
        world.step();
        let v = world.velocity(plate.body).unwrap().0.x;
        if step == 0 {
            assert!((v / 7.4884 - 1.0).abs() < 1e-3, "first step {v}");
        }
        assert!(v > last && v < 20.0, "step {step}: {v} after {last}");
        last = v;
    }
    assert!(last > 19.8, "{last}");
}

/// The plate that is as light as the last, tumbling free in a wind that gusts by a third four times a second, goes as it does with its
/// damping worked out anew at every step, to a two-hundredth of its speed (decisions §1424).
#[test]
fn a_damping_kept_for_some_steps_flies_the_plate_the_same() {
    let fly = |anew: bool| {
        let (mut world, mut plate) = boxed(DVec3::ZERO, DVec3::new(0.02, 1.0, 0.5), 200.0);
        let mut track = Vec::new();
        for step in 0..480 {
            let gust = kn_math::det::sin(f64::from(step) * 0.1);
            if anew {
                plate.stiff = super::Stiff::default();
            }
            assert!(plate.load(&mut world, &air(DVec3::new(15.0 + 5.0 * gust, 2.0 * gust, 1.0))));
            world.step();
            track.push(world.velocity(plate.body).unwrap().0);
        }
        track
    };
    let (kept, anew) = (fly(false), fly(true));
    let off = kept.iter().zip(&anew).map(|(a, b)| (*a - *b).length()).fold(0.0, f64::max);
    let most = anew.iter().map(|v| v.length()).fold(0.0, f64::max);
    assert!(off > 0.0 && off < most / 200.0, "{off} m/s of {most}");
}

/// The sprung bar: 2 kg, 0.1 m square and 1 m long along z, on a slider across the wind (y) with a 2 Hz spring and
/// 5 % of critical damping, its faces along x and y.
const BAR: (f64, f64, f64, f64, f64) = (2.0, 0.1, 1.0, 2.0, 0.05);

/// The sprung bar in a wind of `speed` along x, started moving across it at 0.05 m/s: the rate its swing's amplitude
/// grows at, 1/s (negative when it dies away), from its peaks after the first second over `seconds`.
fn swing_rate(speed: f64, seconds: f64) -> f64 {
    let (mass, side, length, hertz, zeta) = BAR;
    let omega = 2.0 * core::f64::consts::PI * hertz;
    let mut world = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let size = DVec3::new(side, side, length);
    let density = KilogramsPerCubicMeter::new(mass / (side * side * length));
    let post = BodyDesc::fixed(Shape::cuboid(DVec3::ONE), Material::WOOD, Pose::new(DVec3::Z * -5.0, DQuat::IDENTITY));
    let post = world.add_body(&post).unwrap();
    let mut desc = BodyDesc::dynamic(Shape::cuboid(size), Material { density, ..Material::WOOD }, Pose::IDENTITY);
    desc.velocity = DVec3::Y * 0.05;
    let bar = world.add_body(&desc).unwrap();
    let mut slider = JointDesc::new(JointKind::Slider { limits: None }, DVec3::Z * 5.0, DVec3::ZERO, DVec3::Y);
    slider.compliance = Compliance {
        linear_stiffness: NewtonsPerMeter::new(mass * omega * omega),
        linear_damping: NewtonSecondsPerMeter::new(2.0 * mass * zeta * omega),
        ..Compliance::default()
    };
    world.add_joint(post, bar, &slider).unwrap();
    let prism = Prism {
        centre: DVec3::ZERO,
        axis: DVec3::Z,
        face: DVec3::X,
        length: Meters::new(length),
        side: Meters::new(side),
    };
    let mut aero = AeroBody::new(bar, Skin { prisms: vec![prism], ..Skin::default() }, Vec::new());
    let medium = air(DVec3::X * speed);
    let dt = world.settings().step.value();
    let (mut t, mut last, mut rising, mut peaks) = (0.0, 0.0, true, Vec::new());
    while t < seconds {
        assert!(aero.load(&mut world, &medium));
        world.step();
        t += dt;
        let y = world.pose(bar).unwrap().position.y.abs();
        if rising && y < last && t > 1.0 {
            peaks.push((t - dt, last));
        }
        rising = y >= last;
        last = y;
    }
    let (Some(&(t0, a0)), Some(&(t1, a1))) = (peaks.first(), peaks.last()) else { return f64::NAN };
    det::ln(a1 / a0) / (t1 - t0)
}

/// AERO-14, galloping: the sprung square bar's lift slope plus drag is `−A₁ = −2.69` (`kn-aero-surface`'s
/// [`Prism`]), so Den Hartog's criterion puts the wind where its swing stops dying away at
/// `U_c = 4 m ζ ω / (ρ h L A₁)` = 15.254 m/s by hand. In still air the swing dies at `ζ ω` = 0.6283/s within 1 %
/// (the spring's own damping, with nothing added by the step); at 0.9 and 1.1 `U_c` it dies and grows, and the wind
/// where the rate crosses zero, between the two in a straight line, is `U_c` within 1 % (AERO-14's band is 10 %).
#[test]
fn aero_14_a_sprung_square_bar_gallops_from_den_hartogs_wind() {
    let (mass, side, length, hertz, zeta) = BAR;
    let omega = 2.0 * core::f64::consts::PI * hertz;
    let onset = 4.0 * mass * zeta * omega / (1.225 * side * length * 2.69);
    assert!((onset - 15.254).abs() < 1e-3, "by hand {onset}");
    let still = swing_rate(0.0, 12.0);
    assert!((still / (-zeta * omega) - 1.0).abs() < 0.01, "still air {still}");
    let (below, above) = (swing_rate(0.9 * onset, 12.0), swing_rate(1.1 * onset, 12.0));
    assert!(below < 0.0 && above > 0.0, "{below} {above}");
    let crossing = 0.9 + 0.2 * below / (below - above);
    assert!((crossing - 1.0).abs() < 0.01, "onset at {crossing} U_c");
}

/// Still sea water, or a current `current` (1025 kg/m³, 1.08e-3 Pa·s, 1500 m/s).
fn sea(current: DVec3) -> Medium {
    Medium {
        wind: current,
        density: KilogramsPerCubicMeter::new(1025.0),
        viscosity: PascalSeconds::new(1.08e-3),
        sound: MetersPerSecond::new(1500.0),
    }
}

/// A rudder: a 1 m by 0.5 m thin blade in ten strips, alone on a 10 kg body at rest 1000 m up with no gravity.
fn rudder() -> (World, AeroBody) {
    let (world, body) = boxed(DVec3::ZERO, DVec3::splat(0.1), 10_000.0);
    let wing = Wing::rectangular(Meters::new(1.0), Meters::new(0.5), 10, Section::thin(0.01));
    let mounted = Mounted { wing, origin: DVec3::ZERO, turn: DQuat::IDENTITY };
    (world, AeroBody::new(body.body, Skin::default(), vec![mounted]))
}

/// A rudder with no way on and its screw's wash over all of it feels what it would in a current of the wash's
/// speed, to 1e-9; with the wash over some of its strips it feels less but not nothing, and a jet that starts
/// behind it does nothing (§5.2's steering with no way on).
#[test]
fn a_rudder_in_a_screws_wash_steers_with_no_way_on() {
    let axis = DVec3::new(1.0, 0.0, 0.35).normalize();
    let centre = DVec3::Y * 1_000.0;
    let wash = Jet { start: centre - axis * 10.0, axis, radius: 100.0, gain: 8.3 };
    let (mut world, mut washed) = rudder();
    assert!(washed.load_in(&mut world, &sea(DVec3::ZERO), &[wash]));
    let (mut world, mut current) = rudder();
    assert!(current.load(&mut world, &sea(axis * 8.3)));
    let (a, b) = (washed.last(), current.last());
    assert!(b.force.length() > 100.0, "{:?}", b.force);
    assert!((a.force - b.force).length() < 1e-9 * b.force.length(), "{:?} against {:?}", a.force, b.force);
    assert!((a.moment - b.moment).length() < 1e-9 * b.moment.length().max(1.0));

    let points: Vec<DVec3> = washed.wings.first().map(|m| m.wing.control_points().collect()).unwrap_or_default();
    let (Some(&first), Some(&last)) = (points.first(), points.last()) else { panic!("no strips") };
    let reach = (last - first - axis * (last - first).dot(axis)).length();
    let some = Jet { start: centre + first - axis * 10.0, radius: 0.5 * reach, ..wash };
    let off = |p: DVec3| p + centre - some.start;
    let inside = points.iter().filter(|&&p| (off(p) - axis * off(p).dot(axis)).length() <= some.radius).count();
    assert!(inside > 0 && inside < points.len(), "{inside} of {}", points.len());
    let (mut world, mut partly) = rudder();
    assert!(partly.load_in(&mut world, &sea(DVec3::ZERO), &[some]));
    let side = partly.last().force.length();
    assert!(side > 0.1 * b.force.length() && side < 0.9 * b.force.length(), "{side}");

    let behind = Jet { start: centre + axis * 10.0, ..wash };
    let (mut world, mut aft) = rudder();
    assert!(aft.load_in(&mut world, &sea(DVec3::ZERO), &[behind]));
    assert!(aft.last().force.length() < 1e-9, "{:?}", aft.last().force);
}

/// A field the same everywhere is only more wind to the wings: a winged box in a 30 m/s wind with a 4 m/s updraft as
/// a field carries the wrench it carries with the updraft in the wind, to 1e-9 of it.
#[test]
fn a_uniform_field_is_wind_to_the_wings() {
    let make = || {
        let (mut world, mut body) = boxed(DVec3::ZERO, DVec3::new(2.0, 0.5, 0.5), 50.0);
        body.reshape(Skin::default());
        let section = Section::thin(0.01);
        let wing = Wing::rectangular(Meters::new(6.0), Meters::new(1.0), 8, section);
        body.wings.push(Mounted { wing, origin: DVec3::ZERO, turn: DQuat::IDENTITY });
        world.step();
        (world, body)
    };
    let (wind, up) = (DVec3::new(-30.0, 0.0, 0.0), DVec3::Z * 4.0);
    let (mut world, mut field) = make();
    assert!(field.load_with(&mut world, &air(wind), &[], &|_| up));
    let (mut world, mut plain) = make();
    assert!(plain.load(&mut world, &air(wind + up)));
    let (a, b) = (field.last(), plain.last());
    let gap = (a.force - b.force).length() + (a.moment - b.moment).length();
    assert!(gap <= 1e-9 * b.force.length().max(1.0), "{a:?} against {b:?}");
    assert!(b.force.length() > 100.0, "the wing carries {b:?}");
}

/// A 4.4 × 1.8 × 1.2 m car's box held at 50 m/s with its floor 120 mm over a road, level and then with its nose 30 mm down and its
/// tail 30 mm up: the road under it pulls it down where the air alone does not, more so with its nose down, and by the square
/// of its speed. Over a hole in the road, or 4 m up, the air under it is open again.
#[test]
fn a_road_under_a_floor_pulls_a_car_down_by_the_square_of_its_speed() {
    let down = |lift: f64, pitch: f64, speed: f64, hole: bool| {
        let (mut world, mut car) = boxed(DVec3::ZERO, DVec3::new(4.4, 1.2, 1.8), 200.0);
        car.over_road(DVec3::X, DVec3::Y);
        let pose = Pose::new(DVec3::Y * (0.6 + lift), DQuat::from_rotation_z(-pitch));
        world.teleport(car.body, pose, DVec3::X * speed, DVec3::ZERO).unwrap();
        car.above(&world, |p| (!hole || p.x.abs() > 0.3).then(|| Meters::new(0.0)));
        assert!(car.load(&mut world, &air(DVec3::ZERO)));
        -(pose.rotation * car.last().force).y
    };
    let rake = 0.03 / 2.2;
    let [open, high, level, raked] = [(0.12, rake, true), (4.0, rake, false), (0.12, 0.0, false), (0.12, rake, false)]
        .map(|(h, p, o)| down(h, p, 50.0, o));
    let slow = down(0.12, rake, 25.0, false);
    println!("open {open:.0} N, high {high:.0}, level {level:.0}, raked {raked:.0}, at half the speed {slow:.0}");
    assert!((open - high).abs() < 1e-6 * raked, "{open} N and {high} N");
    assert!(level > 0.0 && raked > level + 150.0 && raked > 1.5 * open, "{level} N level, {raked} N raked");
    // The skin's friction goes by a little less than the square.
    assert!((slow * 4.0 / raked - 1.0).abs() < 0.02, "{slow} N against {raked}");
}
