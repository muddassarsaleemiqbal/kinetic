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
    /// The posture held last step.
    posture: crate::Posture,
}

/// The reference person standing on a deck whose surface gives the boot a friction of `mu` (the pair's, geometric
/// mean with the boot's 0.7), facing `facing` (a horizontal unit vector), the deck sliding along `x`.
fn on_deck(mu: f64, facing: DVec3, width: Option<f64>, substeps: usize) -> Deck {
    let mut world = World::new(Settings { substeps, ..Settings::default() });
    let standing = Layout::standing(Build::REFERENCE);
    let layout = match width {
        Some(w) => standing.with_stance(kn_units::Meters::new(w)),
        None => standing,
    };
    let turn = DQuat::from_rotation_y((-facing.z).atan2(facing.x));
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
    Deck { world, person, deck, slider, posture: crate::Posture::default() }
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
        self.posture = self.person.balance_posture(&self.world, facing);
        self.person.hold(&mut self.world, &self.posture);
        self.world.step();
    }

    /// The centre of pressure under the feet, world: the feet's contact points weighted by their push, moved by the
    /// stance ankles' torques, which pass from the shanks to the deck through rows of their own rather than through
    /// the soles' contacts (a torque `τ` on the body over the push `N` moves it by `(ŷ × τ) / N`).
    fn pressure(&self) -> Option<DVec3> {
        let p = self.contact_pressure()?;
        let (mut torque, mut push) = (DVec3::ZERO, 0.0);
        let mut touches = Vec::new();
        for (side, foot) in [Segment::FootLeft, Segment::FootRight].into_iter().enumerate() {
            self.world.touches(self.person.body(foot)?, &mut touches);
            push += touches.iter().map(|t| t.force.dot(t.normal).max(0.0)).sum::<f64>();
            let row = self.person.stance_rows.get(side).copied().flatten();
            if let (Some((row, _)), Some(t)) = (row, self.posture.ankle_torques.get(side).copied().flatten())
                && self.world.external_row_force(row).is_some_and(|f| f.abs() > 0.0)
            {
                torque += t;
            }
        }
        let shift = DVec3::Y.cross(torque) / push;
        Some(p + DVec3::new(shift.x, 0.0, shift.z))
    }

    /// The feet's contact points weighted by their push, world.
    fn contact_pressure(&self) -> Option<DVec3> {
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
    ride_wide(mu, facing, None, profile, seconds)
}

/// [`ride`] with the feet `width` apart (m; the hips' spacing when `None`).
fn ride_wide(mu: f64, facing: DVec3, width: Option<f64>, profile: impl Fn(f64) -> f64, seconds: f64) -> Ride {
    ride_n(mu, facing, width, profile, seconds, Settings::default().substeps)
}

/// [`ride_wide`] at `substeps` substeps.
fn ride_n(
    mu: f64,
    facing: DVec3,
    width: Option<f64>,
    profile: impl Fn(f64) -> f64,
    seconds: f64,
    substeps: usize,
) -> Ride {
    let mut d = on_deck(mu, facing, width, substeps);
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
/// one capture step and does not fall, at 1, 2 and 4 substeps. The ramp puts the centre of pressure at the heel
/// 0.1 s in and the capture point runs back off the feet: the one step is back, and the closing step after it lands
/// out at the capture point's side (§378).
#[test]
fn per03a_truck_bed_dry_facing_forward() {
    for substeps in [1, 2, 4] {
        let r = ride_n(0.75, DVec3::X, None, truck, 4.0, substeps);
        eprintln!("dry, facing forward, {substeps} substeps: {r:?}");
        assert!((r.lean - 11.5).abs() <= 1.5, "{substeps}: {r:?}");
        assert!(r.steps <= 1, "{substeps}: {r:?}");
        assert!(!r.fell, "{substeps}: {r:?}");
    }
}

/// PER-03 (a), dry deck, side-on with the feet 0.30 m apart: the person leans 11.5° ± 1.5° into the acceleration
/// with no step and does not fall.
#[test]
fn per03a_truck_bed_dry_side_on() {
    let r = ride_wide(0.75, DVec3::Z, Some(0.30), truck, 4.0);
    eprintln!("dry, side-on: {r:?}");
    assert!((r.lean - 11.5).abs() <= 1.5, "{r:?}");
    assert_eq!(r.steps, 0, "{r:?}");
    assert!(!r.fell, "{r:?}");
}

/// A truck bed driven off at `a` m/s² to 6 m/s, carried on for 2 s and braked to rest at `a`, its ramps at 5 m/s³.
fn trip(a: f64, t: f64) -> f64 {
    let ramp = a / 5.0;
    let leg = ramp + 6.0 / a;
    // The speed `s` into a run up to 6 m/s.
    let run = |s: f64| {
        let up = |s: f64| 2.5 * s * s;
        if s < ramp {
            up(s)
        } else if s < leg - ramp {
            up(ramp) + a * (s - ramp)
        } else {
            6.0 - up((leg - s).max(0.0))
        }
    };
    if t < leg + 2.0 { run(t) } else { 6.0 - run(t - leg - 2.0) }
}

/// P2's truck bed, off and braking at 3 m/s² (0.31 g), the rider facing the way it drives or back, both hands on a rail
/// 1.1 m up: the hands carry what the feet cannot and the person stands without a step (`docs/decisions.md` §636). With
/// no rail even one drive off at 2.5 m/s² puts them down.
#[test]
fn holds_a_rail_through_a_hard_drive() {
    use kn_person_body::skeleton::Side;
    use kn_person_interact::reach::Grip;
    for facing in [DVec3::X, DVec3::NEG_X] {
        let mut d = on_deck(0.75, facing, None, Settings::default().substeps);
        let turn = DQuat::from_rotation_y((-facing.z).atan2(facing.x));
        let hand = turn * DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
        let sides = [(Side::Left, -0.22), (Side::Right, 0.22)];
        let mut grasps = [None; 2];
        let (mut most, mut slip, mut low) = (0.0_f64, 0.0_f64, 9.0_f64);
        for n in 0..(9 * 240_u32) {
            let v = trip(3.0, (f64::from(n) / 240.0 - 1.5).max(0.0));
            let deck = d.world.pose(d.deck).expect("deck").position;
            let ground = deck.y + 0.1;
            let grips =
                sides.map(|(s, z)| (s, Grip { point: deck + turn * DVec3::new(0.33, 0.0, z) + DVec3::Y * 1.2, hand }));
            if n == 240 {
                grasps = grips.map(|(s, g)| d.person.grasp(&mut d.world, s, d.deck, g.point, [300.0; 3]).ok());
            }
            let drive = Drive::Force {
                force: kn_units::Newtons::new(SERVO * v),
                damping: kn_units::NewtonSecondsPerMeter::new(SERVO),
            };
            d.world.set_joint_drive(d.slider, drive);
            let mut posture = d.person.balance_posture(&d.world, facing);
            for (s, g) in &grips {
                let _ = d.person.reach_posture(&d.world, *s, g, kn_units::Radians::new(0.3), &mut posture);
            }
            posture.hands = d.person.hold_on(&d.world, facing, &grasps, ground);
            d.person.hold(&mut d.world, &posture);
            d.world.step();
            // Once the hands have closed on it.
            for g in grasps.iter().flatten().filter(|_| n > 300) {
                most = most.max(g.force(&d.world).length());
                slip = slip.max(g.slip(&d.world));
            }
            low = low.min(d.person.centre_of_mass(&d.world).0.y - ground);
        }
        eprintln!("facing {facing}: a hand to {most:.0} N, slipping {:.1} mm, centre down to {low:.2} m", 1e3 * slip);
        assert!(d.person.steps_taken() == 0 && low > 0.85 && grasps.iter().all(Option::is_some), "{facing}");
        assert!(most < 130.0 && slip < 0.003, "{facing}: {most} {slip}");
    }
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

/// PER-03 (b): the walkway swaying ±0.2 m at 0.4 Hz, side-on with the feet 0.30 m apart (PER-03 (a)'s side-on
/// stance): no step.
#[test]
fn per03b_crane_sway_wide_side_on() {
    let w = core::f64::consts::TAU * 0.4;
    let r = ride_wide(0.75, DVec3::Z, Some(0.30), move |t: f64| 0.2 * w * (w * t).sin(), 6.25);
    eprintln!("±0.2 m side-on: {r:?}");
    assert_eq!(r.steps, 0, "{r:?}");
    assert!(!r.fell, "{r:?}");
}

/// PER-02 (c) on a deck carried at 3 m/s: the fall machine reads the body's motion over the deck, so a person knocked
/// over on it lies still on it as on the ground (§377); over the world they would never be still.
#[test]
fn per02c_lying_still_on_a_moving_deck() {
    let facing = DVec3::X;
    let mut d = on_deck(0.75, facing, None, Settings::default().substeps);
    let rate = 1.0 / d.world.settings().step.value();
    for _ in 0..240 {
        d.step(0.0, facing);
    }
    // Brought up to 3 m/s at 0.5 m/s², then carried on for a second.
    for n in 1..=(7 * 240_u32) {
        d.step((0.5 * f64::from(n) / rate).min(3.0), facing);
    }
    assert_eq!(d.person.fall_state(), kn_person_balance::fall::State::Standing);
    assert_eq!(d.person.steps_taken(), 0);
    let pelvis = d.person.body(Segment::Pelvis).expect("pelvis");
    let at = d.world.pose(pelvis).expect("pose").position;
    d.world.apply_force(pelvis, DVec3::X * 200.0 * rate, at);
    let mut lying = None;
    for n in 1..=(3 * 240_u32) {
        d.step(3.0, facing);
        if lying.is_none() && matches!(d.person.fall_state(), kn_person_balance::fall::State::Lying { .. }) {
            lying = Some(f64::from(n) / rate);
        }
    }
    let speed = d.person.centre_of_mass(&d.world).1.x;
    eprintln!("on a deck at 3 m/s: lying at {lying:?} s, the centre of mass at {speed:.3} m/s");
    assert!(lying.is_some_and(|t| t <= 3.0), "{lying:?}");
}
