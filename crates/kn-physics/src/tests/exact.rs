//! Contact against the answers that can be worked out by hand: the angle at which a block lets go, and the speed a
//! sliding ball keeps when it starts to roll. Gate rows R2 and R3 of `docs/roadmap/phase-1-gate.md` ask for cases
//! whose answer is known exactly rather than measured, so that a change in the solver is caught by arithmetic.

use kn_math::{DQuat, DVec3};

use super::{ground, sixtieth};
use crate::{BodyDesc, Material, Pose, Shape, World};

/// Gravity, m/s², as the rest of the engine takes it.
const G: f64 = 9.806_65;

/// A 1 m box of friction `mu` on a slab of the same, tilted `degrees` about world z, stepped `steps` sixtieths of a
/// second: how far it slid along the slope's face, m. The box starts exactly touching, so it neither drops nor
/// bounces.
fn slid(degrees: f64, mu: f64, steps: u32) -> f64 {
    let mut w = World::default();
    let tilt = DQuat::from_rotation_z(degrees.to_radians());
    let grip = Material { friction: mu, ..Material::WOOD };
    let slab = Pose { position: DVec3::ZERO, rotation: tilt };
    w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::new(40.0, 1.0, 10.0)), grip, slab)).unwrap();
    let start = tilt * DVec3::Y;
    let box_ = Shape::cuboid(DVec3::splat(1.0));
    let body = w.add_body(&BodyDesc::dynamic(box_, grip, Pose { position: start, rotation: tilt })).unwrap();
    for _ in 0..steps {
        sixtieth(&mut w);
    }
    let moved = w.pose(body).unwrap().position - start;
    let normal = tilt * DVec3::Y;
    (moved - normal * moved.dot(normal)).length()
}

/// How far the block should have slid by `steps` sixtieths of a second on a slope `degrees` past the angle of friction for `mu`, m:
/// `½ g cos θ (tan θ − μ) t²` (Coulomb's law; Meriam & Kraige, *Statics*, section 6/2, and *Dynamics*, section 3/4).
fn by_hand(degrees: f64, mu: f64, steps: u32) -> f64 {
    let t = degrees.to_radians();
    let seconds = f64::from(steps) / 60.0;
    0.5 * G * t.cos() * (t.tan() - mu) * seconds * seconds
}

/// A block holds on a slope up to the angle of friction, `arctan μ`, and lets go past it. A tenth of a degree either
/// side of 30.9638°, the angle for `μ = 0.6`: below it the block stands, and above it it slides the
/// `½ g cos θ (tan θ − μ) t²` the slope's leftover 0.02 m/s² gives, 250 mm in five seconds, within a part in a
/// thousand of the hand value. Gate row R3 asks for the angle within a tenth of a degree, and this is it. Standing, it gives half a millimetre along the
/// slope as its load arrives, as it gives a quarter into it, and no more after (§1580).
///
/// Before §1417 the block stopped after 2.6 mm: it was slower than the sleep speed, so it counted as still whatever
/// its points did, and a steady slope does not wake a sleeping tree.
#[test]
fn a_block_holds_below_the_angle_of_friction_and_slides_above_it() {
    let mu: f64 = 0.6;
    let angle = mu.atan().to_degrees();
    let [early, held] = [60, 300].map(|steps| slid(angle - 0.1, mu, steps));
    let went = slid(angle + 0.1, mu, 300);
    let want = by_hand(angle + 0.1, mu, 300);
    assert!(held < 1e-3, "slid {held} m at {:.4}°, a tenth of a degree below the angle of friction", angle - 0.1);
    assert!((held - early).abs() < 1e-5, "it went on from {early} m at one second to {held} m at five");
    assert!((went - want).abs() < 0.001 * want, "slid {went} m at {:.4}°, not the {want} m by hand", angle + 0.1);
}

/// Two degrees past the angle of friction the block slides for good, and how far it goes in five seconds is
/// `½ g cos θ (tan θ − μ) t²` to a part in thirty thousand. This is the plain Coulomb check with a signal large
/// enough to drown the first contact's settling: 4.989 m.
#[test]
fn a_block_well_past_the_angle_of_friction_slides_as_coulombs_law_says() {
    let mu: f64 = 0.6;
    let angle = mu.atan().to_degrees() + 2.0;
    let went = slid(angle, mu, 300);
    let want = by_hand(angle, mu, 300);
    assert!((went - want).abs() < 0.001 * want, "slid {went} m, not the {want} m by hand");
}

/// A ball thrown along the ground with no spin slides, and the friction under it both slows it and spins it up until
/// the two meet: a solid sphere starts rolling at five sevenths of the speed it was thrown at, whatever the friction
/// under it (Routh, *Dynamics of a System of Rigid Bodies*, Part I, the sphere on a rough plane; Meriam & Kraige,
/// *Dynamics*, section 6/8). The time it takes is `2 v / (7 μ g)`, 0.18 s here, so a second is long past it.
#[test]
fn a_sliding_ball_ends_rolling_at_five_sevenths_of_its_speed() {
    let r = 0.25;
    let thrown = 4.0;
    let mut w = World::default();
    ground(&mut w);
    let mut desc = BodyDesc::dynamic(
        Shape::Sphere { radius: kn_units::Meters::new(r) },
        Material::STEEL,
        Pose::at(DVec3::new(0.0, r, 0.0)),
    );
    desc.velocity = DVec3::new(thrown, 0.0, 0.0);
    let ball = w.add_body(&desc).unwrap();
    let mu = (Material::STEEL.friction * Material::CONCRETE.friction).sqrt();
    let slipped_for = 2.0 * thrown / (7.0 * mu * G);
    assert!(slipped_for < 0.5, "the ball slips for {slipped_for} s, too long for a one-second test");
    for _ in 0..60 {
        sixtieth(&mut w);
    }
    let (along, turning) = w.velocity(ball).unwrap();
    let want = 5.0 / 7.0 * thrown;
    assert!((along.x - want).abs() < 0.01 * want, "rolls at {} m/s, not {want}", along.x);
    let sideways = DVec3::new(0.0, along.y, along.z).length();
    assert!(sideways < 1e-3, "rolls off its line at {sideways} m/s");
    assert!((-turning.z * r - along.x).abs() < 0.01 * want, "turns at {} rad/s, not {}", -turning.z, along.x / r);
}

/// A stack of `n` 1 m planks, each stepped out over the one below by `share / (2 k)` of its length, the top one
/// `k = 1`: at `share = 1` the stack reaches the harmonic overhang, the farthest a single-wide stack can lean
/// (Johnson, *American Mathematical Monthly* 62, 1955), and every joint's thrust sits exactly on its edge. Stepped
/// `steps` sixtieths: how far the top plank's centre fell, m.
fn overhung(n: u32, share: f64, steps: u32) -> f64 {
    let mut w = World::default();
    ground(&mut w);
    let plank = DVec3::new(1.0, 0.1, 0.4);
    let mut x = 0.0;
    let mut top = DVec3::ZERO;
    let mut highest = None;
    for i in 0..n {
        let k = n - i;
        let at = DVec3::new(x, 0.05 + f64::from(i) * 0.1, 0.0);
        let body = w.add_body(&BodyDesc::dynamic(Shape::cuboid(plank), Material::WOOD, Pose::at(at))).unwrap();
        if k > 1 {
            x += share / (2.0 * f64::from(k - 1));
        }
        top = at;
        highest = Some(body);
    }
    for _ in 0..steps {
        sixtieth(&mut w);
    }
    top.y - w.pose(highest.unwrap()).unwrap().position.y
}

/// A stack leaning nine tenths of the way to the harmonic overhang stands, and one leaning the whole way falls. The
/// limit is `(L/2)(1 + 1/2 + ... + 1/n)`, 1.4645 m for ten 1 m planks, and at it every joint above the bottom has the
/// weight above it bearing exactly on its edge: neutral equilibrium, which any engine and any real stack must drop.
/// The engine's own boundary is between 0.92, where the stack settles 24 mm and stands, and 0.94, where it falls to
/// the ground: so it holds a single-wide stack to within 8 % of a limit no stack can quite reach.
#[test]
fn a_stack_leaning_most_of_the_harmonic_overhang_stands_and_one_at_the_limit_falls() {
    let stood = overhung(10, 0.9, 600);
    let fell = overhung(10, 1.0, 600);
    assert!(stood < 0.05, "the stack at nine tenths of the overhang dropped {stood} m in 10 s");
    assert!(fell > 0.3, "the stack at the overhang itself dropped only {fell} m in 10 s");
}

/// Ten planks stacked square settle 8.8 mm, 0.88 mm a joint, in their first second, and then do not sink by so much
/// as a micron in the four minutes after: the same 8.787 mm at 1 s, at 10 s, at 1 minute and at 4 minutes. Gate row
/// R3 asks a standing stack for under a millimetre of drift over ten minutes, and this is the strict form of it: once
/// the joints have taken their load, the drift is not small but zero. The settle itself is the contact's own give at
/// the moment the load arrives, not creep, and it is the engine's to account for: a joint carrying one plank gives
/// 0.88 mm, which a sharp eye could see as sag in a tall stack.
#[test]
fn a_square_stack_settles_once_and_then_does_not_sink() {
    let second = overhung(10, 0.0, 60);
    let minutes = overhung(10, 0.0, 14_400);
    assert!(second < 0.01, "the stack settled {second} m in its first second");
    assert!((minutes - second).abs() < 1e-6, "it sank {} m more over the four minutes after", minutes - second);
}

/// The corners of a cube of half-side `a` where it meets the floor, as `(x, z)` offsets from its centre.
fn corners(a: f64) -> [(f64, f64); 4] {
    [(a, a), (a, -a), (-a, a), (-a, -a)]
}

/// The friction of four equally loaded corner points on a square sliding at `v = (vx, vz)` and turning at `spin`
/// about the upright: the acceleration of the centre, m/s², and the angular acceleration, rad/s², for friction `mu`
/// and a squared radius of gyration `k2`. Each point carries a quarter of the weight and its friction opposes its own
/// slip, so force and torque are an exact sum of four terms rather than an integral over the face.
fn corner_friction(v: (f64, f64), spin: f64, (mu, a, k2): (f64, f64, f64)) -> ((f64, f64), f64) {
    let share = mu * G / 4.0;
    let (mut force, mut torque) = ((0.0, 0.0), 0.0);
    for (x, z) in corners(a) {
        // The material point's own velocity: the centre's, and the turn's `ω ŷ × r`.
        let (ux, uz) = (v.0 + spin * z, v.1 - spin * x);
        let speed = ux.hypot(uz);
        if speed <= 0.0 {
            continue;
        }
        let (dx, dz) = (ux / speed, uz / speed);
        force = (force.0 - share * dx, force.1 - share * dz);
        torque -= share * (z * dx - x * dz) / k2;
    }
    (force, torque)
}

/// A sliding and turning square: its centre's velocity in its own axes, its turn rate, the angle it has turned and
/// where its centre has got to in the world.
#[derive(Clone, Copy, Default)]
struct Spun {
    v: (f64, f64),
    spin: f64,
    turned: f64,
    at: (f64, f64),
}

impl Spun {
    /// Its rates of change: the friction of the four corners in the body's own axes, the turn carrying those axes
    /// round with it, and the centre's velocity read back into the world.
    fn rates(self, body: (f64, f64, f64)) -> Self {
        let (force, torque) = corner_friction(self.v, self.spin, body);
        let (sin, cos) = self.turned.sin_cos();
        Self {
            // The body's axes turn under it, so the centre's velocity in them loses `ω ŷ × v`.
            v: (force.0 - self.spin * self.v.1, force.1 + self.spin * self.v.0),
            spin: torque,
            turned: self.spin,
            at: (self.v.0 * cos + self.v.1 * sin, -self.v.0 * sin + self.v.1 * cos),
        }
    }

    /// This state carried `part` seconds along `rates`.
    fn along(self, rates: Self, part: f64) -> Self {
        Self {
            v: (self.v.0 + rates.v.0 * part, self.v.1 + rates.v.1 * part),
            spin: self.spin + rates.spin * part,
            turned: self.turned + rates.turned * part,
            at: (self.at.0 + rates.at.0 * part, self.at.1 + rates.at.1 * part),
        }
    }
}

/// Where a square that starts sliding at `v0` along x and turning at `spin0` about the upright comes to rest, m from
/// where it started, by fourth-order Runge-Kutta at `h` seconds on [`corner_friction`]. Sliding and turning die away
/// together and reach zero at the same instant, so the walk ends when both are spent (Voyenli and Eriksen,
/// *Am. J. Phys.* 53, 1985; Farkas, Bartels, Unger and Wolf, *Phys. Rev. Lett.* 90, 2003).
fn spun_by_hand(v0: f64, spin0: f64, body: (f64, f64, f64), h: f64) -> ((f64, f64), f64) {
    let mut now = Spun { v: (v0, 0.0), spin: spin0, ..Spun::default() };
    for _ in 0..4_000_000_u32 {
        if now.v.0.hypot(now.v.1) < 1e-7 && now.spin.abs() < 1e-7 {
            break;
        }
        let one = now.rates(body);
        let two = now.along(one, h / 2.0).rates(body);
        let three = now.along(two, h / 2.0).rates(body);
        let four = now.along(three, h).rates(body);
        let mean = |a: f64, b: f64, c: f64, d: f64| (a + 2.0 * b + 2.0 * c + d) / 6.0;
        let rates = Spun {
            v: (mean(one.v.0, two.v.0, three.v.0, four.v.0), mean(one.v.1, two.v.1, three.v.1, four.v.1)),
            spin: mean(one.spin, two.spin, three.spin, four.spin),
            turned: mean(one.turned, two.turned, three.turned, four.turned),
            at: (mean(one.at.0, two.at.0, three.at.0, four.at.0), mean(one.at.1, two.at.1, three.at.1, four.at.1)),
        };
        now = now.along(rates, h);
    }
    (now.at, now.turned)
}

/// A 1 m square plate `thick` m thick, of friction `mu`, set sliding at `v0` along x and turning at `spin0` about the
/// upright on a floor of the same friction: where its centre ends up, m from where it started, and how far it turned,
/// rad. A plate, not a cube: friction acts at the floor and the body's weight through its centre, so a tall body's
/// load shifts to its leading corners as it slows (a quarter of it for a cube at `μ = 0.5`), and then the four
/// corners no longer carry equal shares.
fn spun(v0: f64, spin0: f64, (mu, thick): (f64, f64), steps: u32) -> ((f64, f64), f64) {
    let mut w = World::default();
    let grip = Material { friction: mu, ..Material::WOOD };
    w.add_body(&BodyDesc::fixed(
        Shape::cuboid(DVec3::new(100.0, 1.0, 100.0)),
        grip,
        Pose::at(DVec3::new(0.0, -0.5, 0.0)),
    ))
    .unwrap();
    let start = DVec3::new(0.0, thick / 2.0, 0.0);
    let shape = Shape::cuboid(DVec3::new(1.0, thick, 1.0));
    let body = w.add_body(&BodyDesc::dynamic(shape, grip, Pose::at(start))).unwrap();
    w.launch(body, Pose::at(start), (DVec3::new(v0, 0.0, 0.0), DVec3::new(0.0, spin0, 0.0)), &[]).unwrap();
    for _ in 0..steps {
        sixtieth(&mut w);
    }
    let pose = w.pose(body).unwrap();
    let moved = pose.position - start;
    // The turn about the upright, from the rotated x axis.
    let turned = (pose.rotation * DVec3::X).z.atan2((pose.rotation * DVec3::X).x);
    ((moved.x, moved.z), -turned)
}

/// A plate set sliding and turning at once comes to rest where the four corners' own friction says it should, and
/// having turned as far. Gate row R3's last case that can be built: the slide and the turn die away together and stop
/// at the same instant, so the path depends on both at every moment and no part of it can be worked out from either
/// alone.
///
/// The answer is the exact sum over four equally loaded corner points, not the integral over a continuous face: a
/// rigid square on a rigid floor is statically indeterminate, and the engine's own contact carries the load at the
/// four corners of the face, so that is the body this case is about. It is a 10 mm plate and not a cube because
/// friction acts at the floor while the weight acts through the centre: a cube at `μ = 0.5` shifts a quarter of its
/// load to its leading corners as it slows, and the four shares are then not equal. The cube ends 1.6 % further out
/// than equal shares would put it, which is the load shift and not the solver.
///
/// Two starts, each stepped three seconds: a slide-led one (2 m/s, 2 rad/s) and a turn-led one (0.5 m/s, 6 rad/s).
/// The engine ends the first 0.4441 m out where the hand answer says 0.4442, and turned 0.3103 rad where it says
/// 0.3090, so both starts hold within half a percent where the row asks for one.
#[test]
fn a_plate_sliding_and_turning_stops_where_the_corners_say() {
    let (mu, a, thick) = (0.5, 0.5, 0.01);
    // A square's squared radius of gyration about the upright, `(sx² + sz²) / 12` for a 1 m square.
    let k2 = 1.0 / 6.0;
    for (v0, spin0) in [(2.0, 2.0), (0.5, 6.0)] {
        let (want, turn) = spun_by_hand(v0, spin0, (mu, a, k2), 1e-5);
        let (got, turned) = spun(v0, spin0, (mu, thick), 180);
        let (far, aim) = (got.0.hypot(got.1), want.0.hypot(want.1));
        assert!(
            (far - aim).abs() <= 0.01 * aim,
            "from {v0} m/s and {spin0} rad/s the plate's centre ended {far:.4} m away ({:.4}, {:.4}), where the \
             corners' friction says {aim:.4} m ({:.4}, {:.4})",
            got.0,
            got.1,
            want.0,
            want.1
        );
        assert!(
            (turned - turn).abs() <= 0.01 * turn.abs(),
            "from {v0} m/s and {spin0} rad/s the plate turned {turned:.4} rad, where the corners' friction says \
             {turn:.4}"
        );
    }
}

/// A round stone arch of `blocks` voussoirs over a half circle of mean radius `radius`, its stones `thick` through
/// and 0.6 m deep, standing on two more voussoirs built into the ground below the springing. Stepped `steps`
/// sixtieths: how far the farthest free stone moved, m.
///
/// Each stone is a wedge, wider at its outer face than its inner by the thickness times the tangent of half its own
/// angle, and placed about its centre of mass, which sits a little outside the mean radius.
fn arch(blocks: u32, radius: f64, thick: f64, steps: u32, grip: f64) -> f64 {
    arch_in(World::default(), blocks, radius, thick, steps, grip)
}

/// [`arch`] in the empty world `w`, stepped as it is set.
fn arch_in(mut w: World, blocks: u32, radius: f64, thick: f64, steps: u32, grip: f64) -> f64 {
    let stone = Material { friction: grip, ..Material::CONCRETE };
    let span = core::f64::consts::PI / f64::from(blocks);
    let half_angle = (span / 2.0).tan();
    let half = DVec3::new((radius + thick / 2.0) * half_angle, thick / 2.0, 0.3);
    let shape = Shape::Wedge { half_extents: half, taper: kn_units::Meters::new(thick * half_angle) };
    let out = -shape.centroid_rise();
    let mut free = Vec::new();
    for k in 0..blocks + 2 {
        let angle = (f64::from(k) - 0.5) * span;
        let (sin, cos) = (kn_math::det::sin(angle), kn_math::det::cos(angle));
        let along = DVec3::new(-sin, cos, 0.0);
        let inward = DVec3::new(-cos, -sin, 0.0);
        let turn = kn_math::DQuat::from_mat3(&kn_math::DMat3::from_cols(along, inward, DVec3::Z));
        let at = DVec3::new(cos, sin, 0.0) * (radius + out);
        let pose = Pose::new(at, turn);
        // The two outside the half circle are the abutments, built into the ground.
        let free_stone = (1..=blocks).contains(&k);
        let desc = if free_stone { BodyDesc::dynamic(shape, stone, pose) } else { BodyDesc::fixed(shape, stone, pose) };
        let body = w.add_body(&desc).unwrap();
        if free_stone {
            free.push((body, at));
        }
    }
    let (step, until) = (w.settings().step.value(), f64::from(steps) / 60.0);
    for _ in (0_u32..).take_while(|&k| (f64::from(k) + 0.5) * step < until) {
        w.step();
    }
    free.iter().map(|&(b, at)| (w.pose(b).unwrap().position - at).length()).fold(0.0, kn_math::det::max)
}

/// A round stone arch stands under its own weight only if it is thick enough for the line of thrust to stay inside
/// every joint. For a half circle of uniform thickness the exact ratio of thickness to mean radius is Milankovitch's
/// 0.1075 (Heyman's simpler analysis gives 0.106), and the arch is the severest contact case there is: it holds only
/// if every joint finds its thrust and its friction together.
///
/// Gate row R3: twenty stones stand at 0.115 and fall at 0.100, with the contacts sixteen times stiffer than a game's and the step as
/// much finer. At 30 Hz a contact sags 0.28 mm under its own body's weight, the thrust carries several stones', and twenty-one joints
/// that each give lower the crown by 17 mm: such an arch has another shape than the one the mathematics is about, and falls at 0.14. At 480 Hz
/// it settles a tenth of a millimetre. Twenty stones are not the excuse: a thrust line through this arch's own joints gives 0.1088 (§1482). What had it fall at
/// 0.12 at any stiffness was five joints of twenty-one that began with one corner (§1514).
#[test]
fn a_round_arch_stands_and_falls_where_the_mathematics_says() {
    let fine = || {
        World::new(crate::Settings {
            step: kn_units::Seconds::new(1.0 / 3_840.0),
            contact_hertz: 480.0,
            ..crate::Settings::default()
        })
    };
    let (stands, falls) = (arch_in(fine(), 20, 1.0, 0.115, 120, 0.8), arch_in(fine(), 20, 1.0, 0.100, 90, 0.8));
    println!("0.115 of its radius: {:.3} mm; 0.100: {falls:.3} m", 1e3 * stands);
    assert!(stands < 5e-4, "0.115 of its radius, the arch moved {stands} m in 2 s");
    assert!(falls > 0.5, "0.100 of its radius, the arch moved only {falls} m in 1.5 s");
}

/// At the settings a game runs at, twenty stones stand from 0.15 and settle 18 mm.
#[test]
fn a_round_arch_stands_when_it_is_thick_and_falls_when_it_is_thin() {
    let thick = arch(20, 1.0, 0.20, 180, 0.8);
    let thin = arch(20, 1.0, 0.05, 180, 0.8);
    assert!(thick < 0.025, "a fifth as thick as its radius, the arch moved {thick} m in 3 s");
    assert!(thin > 0.5, "a twentieth as thick, the arch moved only {thin} m in 3 s");
}

/// A tower of thin boards, 88 mm by 63 by 5 at `size` 1, two leaning against one another in a Λ, `lean` degrees off the vertical, with a third
/// lying flat across their top, and on that another Λ and another flat card. A leaning card stands on the inner edge of its foot, its
/// inner top edge meets the other's, and the flat one lies on their outer top edges. The feet hold only by friction, which has to be at least the tangent of the lean.
/// Stepped `steps` sixtieths: how far the card that is farthest from where it was put is from there, once a second has gone and at the end.
fn card_tower(mut w: World, (size, lean): (f64, f64), steps: u32) -> [f64; 2] {
    let card = Material { friction: 0.6, ..Material::WOOD };
    ground(&mut w);
    let (long, thick, deep) = (0.088 * size, 0.005 * size, 0.063 * size);
    let tilt = lean.to_radians();
    let (sin, cos) = (kn_math::det::sin(tilt), kn_math::det::cos(tilt));
    let tall = long * cos + thick * sin;
    let mut cards = Vec::new();
    let mut put = |w: &mut World, half: DVec3, at: Pose| {
        cards.push((w.add_body(&BodyDesc::dynamic(Shape::cuboid(half), card, at)).unwrap(), at.position));
    };
    for storey in 0..2 {
        let foot = f64::from(storey) * (tall + thick);
        for side in [-1.0, 1.0] {
            let at = DVec3::new(side * 0.5 * (long * sin + thick * cos), foot + 0.5 * tall, 0.0);
            let turn = kn_math::DQuat::from_rotation_z(side * tilt);
            put(&mut w, DVec3::new(thick, long, deep), Pose::new(at, turn));
        }
        put(&mut w, DVec3::new(long, thick, deep), Pose::at(DVec3::new(0.0, foot + tall + 0.5 * thick, 0.0)));
    }
    let off = |w: &World| {
        cards.iter().map(|&(c, at)| (w.pose(c).unwrap().position - at).length()).fold(0.0, kn_math::det::max)
    };
    let (step, mut early) = (w.settings().step.value(), 0.0);
    for sixtieths in 1..=steps {
        for _ in (0_u32..).take_while(|&k| (f64::from(k) + 0.5) * step < 1.0 / 60.0) {
            w.step();
        }
        if sixtieths == 60 {
            early = off(&w);
        }
    }
    [early, off(&w)]
}

/// A ten-to-one stack: a 10 kg steel block on a 1 kg one, which iterative solvers are known to let sink into one
/// another, because the light body's row is solved with the heavy one's weight on it. Stepped `steps` sixtieths: how
/// far the worst block is at the end from where it was put.
fn heavy_on_light(steps: u32) -> f64 {
    let mut w = World::default();
    ground(&mut w);
    let light = Shape::cuboid(DVec3::new(0.3, 0.1, 0.3));
    let heavy = Shape::cuboid(DVec3::new(0.3, 0.1, 0.3));
    let weigh = |shape: &Shape, kg: f64| kn_body::MassProperties {
        mass: kn_units::Kilograms::new(kg),
        inertia: [kn_units::KilogramMetersSquared::new(kg * 0.1 * 0.1 / 6.0); 3],
        volume: shape.volume(),
    };
    let under =
        BodyDesc::dynamic(light, Material::WOOD, Pose::at(DVec3::new(0.0, 0.05, 0.0))).with_mass(weigh(&light, 1.0));
    let over =
        BodyDesc::dynamic(heavy, Material::STEEL, Pose::at(DVec3::new(0.0, 0.15, 0.0))).with_mass(weigh(&heavy, 10.0));
    let blocks = [w.add_body(&under).unwrap(), w.add_body(&over).unwrap()];
    for _ in 0..steps {
        sixtieth(&mut w);
    }
    let put = [under.pose.position, over.pose.position];
    blocks.iter().zip(put).map(|(&b, at)| (w.pose(b).unwrap().position - at).length()).fold(0.0, kn_math::det::max)
}

/// Gate row R3's two standing structures, for the ten minutes it asks: how far each stands from where it was *put*. A test that asked how far they
/// moved after their first second passed on a tower that had fallen in it (§1453, §1580).
///
/// The boards of the tower are ten times a playing card's, 88 cm by 63 by 5, and it stands at a game's own settings at every lean from
/// 5° to 20°, 1.0 mm from where it was put: three contacts' sag of 0.3 mm. The ten-to-one stack is 10 kg of steel on 1 kg of wood, the case iterative
/// solvers are known to let sink into one another because the light body's row carries the heavy one's weight: 4.4 mm, ten times the sag of a
/// contact under the light one's own weight and half as much again.
#[test]
fn a_card_tower_and_a_ten_to_one_stack_stand_for_ten_minutes() {
    let [early, late] = card_tower(World::default(), (10.0, 15.0), 36_000);
    let stack = heavy_on_light(36_000);
    println!("tower {early} m at 1 s and {late} m at ten minutes, stack {stack} m");
    assert!(late < 1.5e-3, "the tower's worst board stands {late} m from where it was put");
    assert!((late - early).abs() < 1e-4, "it went from {early} m to {late} m");
    assert!(stack < 5e-3, "the stack's worst block stands {stack} m from where it was put");
    for lean in [5.0, 10.0, 20.0] {
        let [_, leaning] = card_tower(World::default(), (10.0, lean), 600);
        assert!(leaning < 1.5e-3, "at {lean}° the worst board stands {leaning} m from where it was put");
    }
}

/// A tower of real cards, 5 mm thick, the thinnest the engine takes, stands too where contacts give a quarter as much: at 30 Hz they sag 0.3 mm a load, a
/// sixteenth of a card's thickness, and it sways and falls.
#[test]
fn a_tower_of_real_cards_stands_on_stiffer_contacts() {
    for lean in [10.0, 15.0, 20.0] {
        let settings = crate::Settings { substeps: 2, contact_hertz: 60.0, ..crate::Settings::default() };
        let [_, off] = card_tower(World::new(settings), (1.0, lean), 600);
        println!("{lean}°: {off} m");
        assert!(off < 5e-4, "at {lean}° the worst card stands {off} m from where it was put");
    }
}
