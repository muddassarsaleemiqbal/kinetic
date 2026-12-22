//! PER-07 in the world: buoyancy fresh and salt, a current that sweeps a wader off their feet, and a life jacket.

use kn_math::DVec3;
use kn_person_balance::fall::State;
use kn_person_balance::water::{
    BODY_DENSITY, FRESH_WATER, LIFE_JACKET, Piece, Regime, SEA_WATER, Wading, float_level, regime,
};
use kn_person_body::{Build, Layout, Segment};
use kn_physics::{Pose, Settings, World};
use kn_units::MetersPerSecond;

use super::standing_on;
use crate::water::Water;
use crate::{Person, Posture};

/// Still water of `density` at `level`, with a jacket's `jacket` N.
fn still(level: f64, density: f64, jacket: f64) -> Water {
    Water { level, density, current: DVec3::ZERO, jacket }
}

/// PER-07 (a): the whole body under water is lifted by 776.0 N in fresh water and 796.2 N in the sea (±1 %); standing
/// in a metre of it, by what `kn-person-balance`'s upright wader is.
#[test]
fn per07a_buoyancy() {
    let (mut world, mut person) = standing_on(DVec3::Y);
    for (density, want) in [(FRESH_WATER, 776.0), (SEA_WATER, 796.2)] {
        let got = person.wet(&mut world, &still(10.0, density, 0.0)).buoyancy;
        eprintln!("under {density} kg/m³: {got:.2} N (want {want})");
        assert!((got - want).abs() <= 0.01 * want, "{got}");
    }
    let ground = person.ankles(&world).expect("ankles").y - ankle_height(&person);
    let got = person.wet(&mut world, &still(ground + 1.0, FRESH_WATER, 0.0)).buoyancy;
    let want = Wading::standing(person.layout(), 1.0, 0.0, FRESH_WATER).buoyancy;
    eprintln!("a metre deep: {got:.2} N (upright wader {want:.2} N)");
    assert!((got - want).abs() <= 0.01 * want, "{got} against {want}");
}

/// The ankle's height over the sole.
fn ankle_height(person: &Person) -> f64 {
    person.layout().joint(kn_person_body::Joint::AnkleLeft).map_or(0.0, |p| p.anchor.y)
}

/// What came of standing in a current.
#[derive(Debug)]
struct Waded {
    /// The farthest either foot moved downstream, m.
    slid: f64,
    /// Whether the fall machine left standing.
    fell: bool,
    /// The regime the person ended in.
    regime: Regime,
}

/// The reference person standing balanced in water `depth` deep flowing at `speed` against their face, for
/// `seconds`.
fn wade(depth: f64, speed: f64, seconds: f64) -> Waded {
    let (mut world, mut person) = standing_on(DVec3::Y);
    let ground = person.ankles(&world).expect("ankles").y - ankle_height(&person);
    let water = Water { level: ground + depth, density: FRESH_WATER, current: -DVec3::X * speed, jacket: 0.0 };
    let stature = Build::REFERENCE.stature().value();
    let feet = |w: &World, p: &Person| {
        [Segment::FootLeft, Segment::FootRight].map(|f| p.body(f).and_then(|b| w.pose(b)).map_or(0.0, |q| q.position.x))
    };
    let start = feet(&world, &person);
    let rate = 1.0 / world.settings().step.value();
    let steps = (1_u32..).find(|n| f64::from(*n) >= seconds * rate).unwrap_or(1);
    let mut out = Waded { slid: 0.0, fell: false, regime: regime(depth, stature, Regime::Dry, false) };
    for _ in 0..steps {
        let posture = person.balance_posture(&world, DVec3::X);
        person.hold(&mut world, &posture);
        person.wet(&mut world, &water);
        world.step();
        let now = feet(&world, &person);
        for (a, b) in start.iter().zip(&now) {
            out.slid = out.slid.max(a - b);
        }
        out.fell |= person.fall_state() != State::Standing;
        // Swept: off their feet, or carried downstream by more than a step's slip.
        out.regime = regime(depth, stature, out.regime, out.fell || out.slid > SWEPT);
    }
    out
}

/// How far the feet may slide downstream before the wader counts as swept, m (estimate, `docs/decisions.md` §364).
const SWEPT: f64 = 0.10;

/// PER-07 (b): a metre of river at 1.5 m/s (`h v` 1.5 m²/s, past Abt et al.'s 0.7–1.2) sweeps the wader into
/// swimming; 0.6 m at 0.8 m/s (`h v` 0.48, below the band) leaves them wading.
#[test]
fn per07b_sweep() {
    let swept = wade(1.0, 1.5, 3.0);
    eprintln!("1.0 m at 1.5 m/s: {swept:?}");
    assert_eq!(swept.regime, Regime::Swimming, "{swept:?}");
    let held = wade(0.6, 0.8, 3.0);
    eprintln!("0.6 m at 0.8 m/s: {held:?}");
    assert_eq!(held.regime, Regime::Wading, "{held:?}");
    assert!(!held.fell && held.slid < 0.02, "{held:?}");
}

/// Asked to walk at 1 m/s into a river that deepens by 1 in 5 (or into still water): on their feet for 12 s, slower the
/// deeper and the harder it runs (§637).
#[test]
fn wades_into_a_river() {
    let mut last = f64::INFINITY;
    for (depth, against) in [(0.3, 0.0), (0.6, 0.0), (0.6, 0.5), (1.0, 0.5)] {
        let (mut world, mut person) = standing_on(DVec3::Y);
        let ground = person.ankles(&world).expect("ankles").y - ankle_height(&person);
        let start = person.pelvis(&world).expect("pelvis");
        let (mut low, mut speed) = (f64::INFINITY, 0.0);
        for n in 0..12 * 240 {
            let pace = MetersPerSecond::new(1.0);
            let posture = person.walking_posture(&world, DVec3::X, pace, &|_: f64, _: f64| ground);
            person.hold(&mut world, &posture);
            let at = person.pelvis(&world).expect("pelvis");
            let deep = (0.2 * (at.x - start.x - 1.5)).clamp(0.0, depth);
            if deep > 0.0 {
                let current = DVec3::NEG_X * against;
                person.wet(&mut world, &Water { level: ground + deep, density: FRESH_WATER, current, jacket: 0.0 });
            }
            world.step();
            low = low.min(at.y / start.y);
            // Its mean speed over the last 4 s.
            speed += if n >= 8 * 240 { person.centre_of_mass(&world).1.x / (4.0 * 240.0) } else { 0.0 };
        }
        eprintln!("{depth} m running at {against} m/s against them: {speed:.2} m/s, pelvis down to {low:.2}");
        assert!(low > 0.85, "{depth} m, {against} m/s: {low}");
        assert!(speed > 0.15 && speed < last, "{depth} m, {against} m/s: {speed} after {last}");
        last = speed;
    }
}

/// Adrift in deep fresh water with `jacket` N for `seconds`, the body holding its rest posture (no swimming): the
/// lowest heights over the water, in the last half, of the mouth (the front of the head at its centre's level) and of
/// the head's centre, m. Negative once it went under.
fn adrift(jacket: f64, seconds: f64) -> (f64, f64) {
    let mut world = World::new(Settings::default());
    let layout = Layout::standing(Build::REFERENCE);
    let mut person = Person::spawn(&mut world, layout.clone(), Pose::at(DVec3::ZERO), DVec3::Y, 1).expect("spawn");
    let ground = person.ankles(&world).expect("ankles").y - ankle_height(&person);
    let float = float_level(&layout, FRESH_WATER, LIFE_JACKET).unwrap_or(0.0);
    let water = still(ground + float, FRESH_WATER, jacket);
    let head = person.body(Segment::HeadNeck).expect("head");
    let laid = layout.segments.iter().find(|s| s.segment == Segment::HeadNeck).copied().expect("head segment");
    let rate = 1.0 / world.settings().step.value();
    let steps = (1_u32..).find(|n| f64::from(*n) >= seconds * rate).unwrap_or(1);
    let (mut mouth, mut centre) = (f64::INFINITY, f64::INFINITY);
    for n in 1..=steps {
        person.hold(&mut world, &Posture::default());
        person.wet(&mut world, &water);
        world.step();
        if 2 * n > steps {
            let pose = world.pose(head).expect("head pose");
            let radius = Piece::of(&laid, pose.position, pose.rotation, BODY_DENSITY).radius;
            let up = pose.rotation * DVec3::X;
            let ahead = pose.rotation * (laid.rotation.inverse() * DVec3::X);
            let ahead = (ahead - up * ahead.dot(up)).normalize_or(DVec3::ZERO);
            mouth = mouth.min((pose.position + ahead * radius).y - water.level);
            centre = centre.min(pose.position.y - water.level);
        }
    }
    (mouth, centre)
}

/// PER-07 (c): a 150 N life jacket on the upper chest turns the reference face up and keeps the mouth above the water
/// with no swimming; without it the reference sinks in fresh water.
#[test]
fn per07c_life_jacket() {
    let (mouth, centre) = adrift(LIFE_JACKET, 10.0);
    let (sunk, _) = adrift(0.0, 10.0);
    eprintln!(
        "lowest over the water in the last 5 s: jacket, mouth {mouth:.3} m, head's centre {centre:.3} m; none, mouth {sunk:.3} m"
    );
    assert!(mouth > 0.0, "{mouth}");
    assert!(sunk < 0.0, "{sunk}");
}
