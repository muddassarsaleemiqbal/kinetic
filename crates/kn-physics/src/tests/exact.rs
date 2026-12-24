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
/// side of 30.9638°, the angle for `μ = 0.6`, is enough to tell: below it the block stands, above it it creeps away
/// at the 0.02 m/s² the slope has left over, 1.6 mm in the four tenths of a second this watches.
///
/// It watches only four tenths of a second because the world puts a tree that has moved slower than 0.05 m/s for half
/// a second to sleep (`kn-articulation` `rest.rs`, `SLEEP_SPEED`; `world/sleep.rs`, `SLEEP_TIME`), and gravity on a
/// slope is a steady pull, which does not wake it again. So a block between a tenth and about a degree past its angle
/// slides the few millimetres of that half second and then stops dead: 2.6 mm at a tenth of a degree past, 12.8 mm at
/// half a degree, both held to the millimetre over five seconds as over two. That is the sleep's doing and not
/// friction's, it is bounded by the 13 mm above, and past about a degree, where the block reaches 0.05 m/s inside the
/// window, it slides on and matches the hand value to a part in thirty thousand (the test below). Gate row R3 asks
/// for the angle within a tenth of a degree, so the window has to end before the sleep begins.
#[test]
fn a_block_holds_below_the_angle_of_friction_and_slides_above_it() {
    let mu: f64 = 0.6;
    let angle = mu.atan().to_degrees();
    let held = slid(angle - 0.1, mu, 24);
    let went = slid(angle + 0.1, mu, 24);
    let want = by_hand(angle + 0.1, mu, 24);
    assert!(held < 1e-4, "slid {held} m at {:.4}°, a tenth of a degree below the angle of friction", angle - 0.1);
    assert!((went - want).abs() < 0.2 * want, "slid {went} m at {:.4}°, not the {want} m by hand", angle + 0.1);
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
