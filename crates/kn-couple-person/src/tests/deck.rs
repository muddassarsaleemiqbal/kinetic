//! PER-03 in the world: the person standing on a deck that moves under them.
//!
//! The deck is a 20 t steel slab on a slider along `x` to a fixed anchor, its velocity servoed to a profile by the
//! slider's drive (`F = c (v_want − v)`, implicit, so the slab follows to within its own and the person's
//! reaction).

use kn_math::{DQuat, DVec3};
use kn_person_body::{Build, Layout, Segment};
use kn_physics::{
    BodyDesc, BodyId, Drive, JointDesc, JointId, JointKind, MassProperties, Material, Pose, Settings, Shape, World,
};

use crate::Person;

/// The deck's mass, kg: far above the person's, so their reaction barely moves it.
const DECK_MASS: f64 = 20_000.0;
/// The servo's damping, N·s/m.
const SERVO: f64 = 1.0e8;

/// A deck under the person, and its slider.
struct Deck {
    world: World,
    person: Person,
    deck: BodyId,
    slider: JointId,
}

/// The reference person standing on a deck whose surface gives the boot a friction of `mu` (the pair's, geometric
/// mean with the boot's 0.7), facing `facing` (a horizontal unit vector), the deck sliding along `x`.
fn on_deck(mu: f64, facing: DVec3, substeps: usize) -> Deck {
    let mut world = World::new(Settings { substeps, ..Settings::default() });
    let layout = Layout::standing(Build::REFERENCE);
    let turn = DQuat::from_rotation_arc(DVec3::X, facing);
    let person = Person::spawn(&mut world, layout, Pose::new(DVec3::ZERO, turn), DVec3::Y, 1).expect("spawn");
    let ankles = person.ankles(&world).expect("ankles");
    let lift = person.layout().joint(kn_person_body::Joint::AnkleLeft).map_or(0.0, |p| p.anchor.y);
    let top = ankles.y - lift;
    let surface = Material { friction: mu * mu / crate::BOOT.friction, ..Material::STEEL };
    let size = DVec3::new(12.0, 0.2, 6.0);
    let shape = Shape::cuboid(size);
    let mut mass = MassProperties::of(&shape, &surface);
    let scale = DECK_MASS / mass.mass.value();
    mass.mass = kn_units::Kilograms::new(DECK_MASS);
    mass.inertia = mass.inertia.map(|i| kn_units::KilogramMetersSquared::new(i.value() * scale));
    let centre = DVec3::new(0.0, top - 0.1, 0.0);
    let deck = world.add_body(&BodyDesc::dynamic(shape, surface, Pose::at(centre)).with_mass(mass)).expect("deck");
    let anchor = world
        .add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, Pose::at(centre - DVec3::Y)))
        .expect("anchor");
    world.ignore_contacts(anchor, deck);
    let mut desc = JointDesc::new(JointKind::Slider { limits: None }, DVec3::Y, DVec3::ZERO, DVec3::X);
    desc.anchor_parent = DVec3::Y;
    let slider = world.add_joint(anchor, deck, &desc).expect("slider");
    Deck { world, person, deck, slider }
}

impl Deck {
    /// Steps the world once with the deck servoed to `v` m/s along `x`, the person held by the fall machine and the
    /// balance law, facing `facing`.
    fn step(&mut self, v: f64, facing: DVec3) {
        self.world.set_joint_drive(
            self.slider,
            Drive::Force {
                force: kn_units::Newtons::new(SERVO * v),
                damping: kn_units::NewtonSecondsPerMeter::new(SERVO),
            },
        );
        let posture = self.person.balance_posture(&self.world, facing);
        self.person.hold(&mut self.world, &posture);
        self.world.step();
    }

    /// The centre of pressure under the feet, world: the feet's contact points weighted by their push.
    fn pressure(&self) -> Option<DVec3> {
        let (mut sum, mut weight) = (DVec3::ZERO, 0.0);
        let mut touches = Vec::new();
        for foot in [Segment::FootLeft, Segment::FootRight] {
            self.world.touches(self.person.body(foot)?, &mut touches);
            for t in &touches {
                let push = t.force.dot(t.normal);
                if push > 0.0 {
                    sum += t.at * push;
                    weight += push;
                }
            }
        }
        (weight > 0.0).then(|| sum / weight)
    }

    /// The feet's slide over the deck since `from` (their positions less the deck's travel), the larger, m.
    fn feet(&self) -> [DVec3; 2] {
        let deck = self.world.pose(self.deck).map_or(DVec3::ZERO, |p| p.position);
        [Segment::FootLeft, Segment::FootRight]
            .map(|s| self.person.body(s).and_then(|b| self.world.pose(b)).map_or(DVec3::ZERO, |p| p.position) - deck)
    }
}

/// What came of a ride.
#[derive(Debug)]
struct Ride {
    /// Capture steps taken.
    steps: u32,
    /// Whether the fall machine ever left standing.
    fell: bool,
    /// The lean of the centre of mass over the centre of pressure along the deck's motion, degrees, averaged over the
    /// ride's last second.
    lean: f64,
    /// The farthest either foot slid over the deck, m.
    slide: f64,
    /// The pelvis's largest change of velocity from before the ride, m/s.
    pelvis: f64,
}

/// Stands the person on the deck for 1 s, then servoes the deck to `profile(t)` m/s for `seconds`, watching.
fn ride(mu: f64, facing: DVec3, profile: impl Fn(f64) -> f64, seconds: f64) -> Ride {
    let mut d = on_deck(mu, facing, Settings::default().substeps);
    let rate = 1.0 / d.world.settings().step.value();
    for _ in 0..240 {
        d.step(0.0, facing);
    }
    let pelvis = d.person.body(Segment::Pelvis).expect("pelvis");
    let v0 = d.world.velocity(pelvis).map_or(DVec3::ZERO, |(v, _)| v);
    let feet0 = d.feet();
    let steps = (1_u32..).find(|n| f64::from(*n) >= seconds * rate).unwrap_or(1);
    let last = (1_u32..).find(|n| f64::from(*n) >= rate).unwrap_or(1);
    let mut out = Ride { steps: 0, fell: false, lean: 0.0, slide: 0.0, pelvis: 0.0 };
    let along = DVec3::X;
    let (mut lean, mut count) = (0.0, 0.0);
    for n in 1..=steps {
        let t = f64::from(n) / rate;
        d.step(profile(t), facing);
        out.fell |= d.person.fall_state() != kn_person_balance::fall::State::Standing;
        let now = d.feet();
        out.slide = out.slide.max((now[0] - feet0[0]).length()).max((now[1] - feet0[1]).length());
        let v = d.world.velocity(pelvis).map_or(DVec3::ZERO, |(v, _)| v);
        out.pelvis = out.pelvis.max((v - v0).length());
        if n + last > steps
            && let Some(p) = d.pressure()
        {
            let c = d.person.centre_of_mass(&d.world).0;
            lean += ((c - p).dot(along)).atan2(c.y - p.y).to_degrees();
            count += 1.0;
        }
    }
    out.steps = d.person.steps_taken();
    out.lean = if count > 0.0 { lean / count } else { 0.0 };
    out
}

/// The truck bed's speed: from rest at 5 m/s³ of jerk up to 2.0 m/s², then held (PER-03 (a)).
fn truck(t: f64) -> f64 {
    let ramp = 2.0 / 5.0;
    if t < ramp { 0.5 * 5.0 * t * t } else { 0.5 * 5.0 * ramp * ramp + 2.0 * (t - ramp) }
}

/// PER-03 (a), dry deck (μ 0.75), facing forward: the person leans 11.5° ± 1.5° into the acceleration, takes at most
/// one capture step and does not fall.
///
/// Not met yet (plan 1.33, part 11, §363). Measured on the agreeing solve (§360) with the step of §366 and the
/// stance of §367: with 1 substep, the centre of mass is 0.120 m ahead of the ankles at 0.5 s (0.23 m wanted, the
/// centre of pressure at the heel's 3.5 cm), a step is called at 0.55 s, and it lands at 0.69 s 7 cm behind the
/// stance foot but 9 cm ahead of the capture point, which runs back over the deck faster than the swing reaches it.
/// A second step follows at 2.21 s and the person falls at 2.32 s. Result: steps 2, fell, lean 67.9°. With 4
/// substeps: 0.107 m at 0.5 s, the step called at 0.49 s lands at 0.62 s 6 cm behind the stance foot and 11 cm ahead
/// of the capture point, and the person falls at 1.75 s (steps 1). After §375's knee return and sideways law: steps 1,
/// fell, lean −83° (the body down).
#[test]
#[ignore = "PER-03 (a) facing forward: the capture step on an accelerating deck is not met yet (§363)"]
fn per03a_truck_bed_dry_facing_forward() {
    let r = ride(0.75, DVec3::X, truck, 4.0);
    eprintln!("dry, facing forward: {r:?}");
    assert!((r.lean - 11.5).abs() <= 1.5, "{r:?}");
    assert!(r.steps <= 1, "{r:?}");
    assert!(!r.fell, "{r:?}");
}

/// PER-03 (a), ice (μ 0.10 below the 0.204 the acceleration asks): the boots slip.
#[test]
fn per03a_truck_bed_ice_slips() {
    let r = ride(0.10, DVec3::X, truck, 2.0);
    eprintln!("ice: {r:?}");
    assert!(r.slide > 0.05, "{r:?}");
}

/// PER-03 (c): a one-step +30 m/s² spike on the support (its speed up 0.125 m/s in one step at 240 Hz): no step, the
/// pelvis's change of velocity under 0.15 m/s.
#[test]
fn per03c_spike() {
    let jump = 30.0 / 240.0;
    let r = ride(0.75, DVec3::X, |_| jump, 2.0);
    eprintln!("spike: {r:?}");
    assert_eq!(r.steps, 0, "{r:?}");
    assert!(!r.fell, "{r:?}");
    assert!(r.pelvis < 0.15, "{r:?}");
}

/// PER-03 (b): a crane walkway swaying ±0.1 m at 0.4 Hz, facing along it and side-on: no step.
#[test]
fn per03b_crane_sway() {
    let w = core::f64::consts::TAU * 0.4;
    let sway = |a: f64| move |t: f64| a * w * (w * t).sin();
    for facing in [DVec3::X, DVec3::Z] {
        let r = ride(0.75, facing, sway(0.1), 6.25);
        eprintln!("±0.1 m facing {facing}: {r:?}");
        assert_eq!(r.steps, 0, "{r:?}");
        assert!(!r.fell, "{r:?}");
    }
}
