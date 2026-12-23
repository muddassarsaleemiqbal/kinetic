//! PER-12 in the world: the fifteen-body person climbing a vertical ladder's rungs (`docs/decisions.md` §447).

use kn_math::{DQuat, DVec3};
use kn_person_body::{Joint, Segment};
use kn_person_interact::climb::Conditions;
use kn_person_interact::grip::pull_off;
use kn_physics::{BodyDesc, Drive, JointDesc, JointId, JointKind, MassProperties, Material, Pose, Shape, World};
use kn_units::{KilogramMetersSquared, Kilograms, Meters, NewtonSecondsPerMeter, Newtons};

use super::{stand, standing_on};
use crate::climb::{Climbing, Ladder};

/// The rungs' pitch, m (PER-12's 280 mm).
const PITCH: f64 = 0.28;
/// The rungs' radius, m: a 30 mm rung.
const RADIUS: f64 = 0.015;
/// The rungs: rung 0 on the floor, rung 14 at 3.93 m, five more for the hands.
const RUNGS: u32 = 20;
/// How far behind the rungs' line the person stands, the ball of the foot, m (estimate, §447): about where the hips
/// hang once on the ladder.
const STAND_BACK: f64 = 0.2;
/// The person's weight, N.
const WEIGHT: f64 = 80.0 * 9.806_65;

/// A vertical ladder of [`RUNGS`] fixed rungs across +z, rung 0 on the floor at `x`; its rungs in the person's
/// collision group, so the limbs pass them and hold them only by rows.
fn ladder(world: &mut World, x: f64) -> Ladder {
    let shape = Shape::Capsule { half_length: Meters::new(0.2), radius: Meters::new(RADIUS) };
    let material = Material { friction: 0.6, ..Material::STEEL };
    let rotation = DQuat::from_rotation_y(core::f64::consts::FRAC_PI_2);
    let bottom = DVec3::new(x, RADIUS, 0.0);
    let rungs = (0..RUNGS)
        .map(|k| {
            let at = bottom + DVec3::Y * (PITCH * f64::from(k));
            let rung =
                world.add_body(&BodyDesc::fixed(shape, material, Pose { position: at, rotation })).expect("rung");
            world.set_group(rung, 1);
            rung
        })
        .collect();
    Ladder { rungs, bottom, toward: DVec3::X, pitch: Meters::new(PITCH), radius: Meters::new(RADIUS) }
}

/// How a crane sways a ladder: along or across it by `accel` sin(2π `hertz` t + `phase`), m/s².
#[derive(Clone, Copy, Debug)]
struct Sway {
    way: DVec3,
    accel: f64,
    hertz: f64,
    phase: f64,
}

impl Sway {
    /// The crane's velocity at `t`, from rest over the first second.
    fn velocity(&self, t: f64) -> f64 {
        let w = core::f64::consts::TAU * self.hertz;
        -self.accel / w * (w * t + self.phase).cos() * t.min(1.0)
    }
}

/// The same ladder on a crane of 20 t that slides along `way`: every rung is the crane's.
fn ladder_on_crane(world: &mut World, x: f64, way: DVec3) -> (Ladder, JointId) {
    let bottom = DVec3::new(x, RADIUS, 0.0);
    let at = bottom + DVec3::new(1.0, 2.0, 0.0);
    let shape = Shape::cuboid(DVec3::splat(2.0));
    let mut mass = MassProperties::of(&shape, &Material::STEEL);
    let scale = 20_000.0 / mass.mass.value();
    mass.mass = Kilograms::new(20_000.0);
    mass.inertia = mass.inertia.map(|i| KilogramMetersSquared::new(i.value() * scale));
    let crane =
        world.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(at)).with_mass(mass)).expect("crane");
    let post = world.add_body(&BodyDesc::fixed(shape, Material::STEEL, Pose::at(at + DVec3::Y * 2.0))).expect("post");
    for b in [crane, post] {
        world.set_group(b, 1);
    }
    let slide = JointDesc::new(JointKind::Slider { limits: None }, DVec3::NEG_Y * 2.0, DVec3::ZERO, way);
    let joint = world.add_joint(post, crane, &slide).expect("slider");
    let rungs = (0..RUNGS).map(|_| crane).collect();
    (Ladder { rungs, bottom, toward: DVec3::X, pitch: Meters::new(PITCH), radius: Meters::new(RADIUS) }, joint)
}

/// What came of a climb.
struct Climbed {
    /// When both feet were on the lowest rung, s.
    on: Option<f64>,
    /// When the feet reached rung 14 (3.93 m), s.
    top: Option<f64>,
    /// When the rung broke, s.
    broke: Option<f64>,
    /// The fewest limbs holding rows at any step once on the ladder (before any rung broke).
    least: usize,
    /// The largest force along one of a hand's rows, N.
    hand_row: f64,
    /// The share of the steps with a hand's row at its cap.
    capped: f64,
    /// The largest slip of a holding limb's point from its rung once it had closed on it, m.
    slip: f64,
    /// Whether every body stayed finite.
    finite: bool,
    /// The hips' height at the end, m.
    hips: f64,
    /// The farthest the ladder swung from where it was gripped, m.
    swung: f64,
}

/// The standing person at the foot of a ladder reaches rung 5 with both hands, takes hold, steps on, and climbs for
/// `seconds` under `conditions`, a gust pushing the torso away from the ladder; `breaks` breaks the rung the right
/// hand holds, at the first step from that time on that it holds one.
fn climb(conditions: Conditions, seconds: f64, breaks: Option<f64>) -> (Climbed, Climbing) {
    climb_on(conditions, seconds, breaks, None)
}

/// [`climb`], the ladder on a crane that sways as `sway` once it is held.
fn climb_on(conditions: Conditions, seconds: f64, breaks: Option<f64>, sway: Option<Sway>) -> (Climbed, Climbing) {
    let (mut world, mut person) = standing_on(DVec3::Y);
    stand(&mut world, &mut person, 120);
    let (length, _) = person.layout().sole();
    let ahead = 0.6 * (length.value() - person.layout().heel_behind_ankle().value());
    let (ladder, slider) = match sway {
        Some(s) => {
            let (l, j) = ladder_on_crane(&mut world, ahead + STAND_BACK, s.way);
            (l, Some((j, s)))
        }
        None => (ladder(&mut world, ahead + STAND_BACK), None),
    };
    for _ in 0..240 {
        let mut posture = person.standing_posture(&world, DVec3::X);
        person.reach_for_ladder(&world, &ladder, &mut posture);
        person.hold(&mut world, &posture);
        world.step();
    }
    let gripped = ladder.bottom;
    let mut climbing = person.grip_ladder(&mut world, ladder, conditions).expect("grip");
    let cap = pull_off(1.0, conditions.wet, conditions.assist).value();
    let dt = world.settings().step.value();
    let torso = person.body(Segment::Torso).expect("torso");
    let mut out = Climbed {
        on: None,
        top: None,
        broke: None,
        least: 4,
        hand_row: 0.0,
        capped: 0.0,
        slip: 0.0,
        finite: true,
        hips: 0.0,
        swung: 0.0,
    };
    let mut closed = [false; 4];
    let mut capped = 0_u32;
    let n = (1..).find(|k| f64::from(*k) * dt >= seconds).unwrap_or(1);
    for k in 0..n {
        let t = f64::from(k) * dt;
        if out.broke.is_none()
            && breaks.is_some_and(|b| t >= b)
            && let Some(rung) = climbing.law.holds[0]
        {
            climbing.break_rung(rung);
            assert!(climbing.law.holds[0].is_none(), "let go at once");
            out.broke = Some(t);
        }
        let posture = person.climbing_posture(&mut world, &mut climbing);
        person.hold(&mut world, &posture);
        if conditions.gust.value() > 0.0 {
            let at = world.pose(torso).expect("torso").position;
            world.apply_force(torso, DVec3::NEG_X * conditions.gust.value(), at);
        }
        if let Some((joint, s)) = slider {
            let hold = 1e8;
            let force = Newtons::new(hold * s.velocity(t));
            world.set_joint_drive(joint, Drive::Force { force, damping: NewtonSecondsPerMeter::new(hold) });
        }
        world.step();
        if out.on.is_none() && !climbing.law.mounting {
            out.on = Some(t);
        }
        if out.on.is_some() && out.broke.is_none() {
            out.least = out.least.min(climbing.holding());
        }
        out.swung = out.swung.max((climbing.ladder.bottom - gripped).length());
        let mut at_cap = false;
        for (limb, grasp) in climbing.holds.iter().enumerate() {
            let Some(g) = grasp else {
                closed[limb] = false;
                continue;
            };
            closed[limb] |= g.slip(&world) < 0.02;
            if closed[limb] {
                out.slip = out.slip.max(g.slip(&world));
            }
            if limb == 0 || limb == 2 {
                let along = g.force(&world).abs().max_element();
                out.hand_row = out.hand_row.max(along);
                at_cap |= along >= cap - 1e-6;
            }
        }
        capped += u32::from(at_cap);
        out.finite &= Segment::ALL.iter().all(|s| {
            world.pose(person.body(*s).expect("body")).is_some_and(|p| p.position.is_finite() && p.rotation.is_finite())
        });
        if out.top.is_none() && climbing.law.feet().is_some_and(|f| f >= 14) && climbing.law.moving.is_none() {
            out.top = Some(t);
        }
    }
    out.capped = f64::from(capped) / f64::from(n);
    out.hips = person.anchor(&world, Joint::HipLeft).map_or(0.0, |h| h.y);
    (out, climbing)
}

/// The climb's time from both feet on the lowest rung to the top, s.
fn climbed(c: &Climbed) -> Option<f64> {
    Some(c.top? - c.on?)
}

/// Dry rungs, no gust, no assist.
fn dry() -> Conditions {
    Conditions { weight: Newtons::new(WEIGHT), wet: 0.0, gust: Newtons::new(0.0), assist: false }
}

/// PER-12 (a) in the world: dry rungs, the 4 m ladder climbed in 8–14 s from stepping on, with three or four limbs
/// holding rows at every 240 Hz step, no hold slipping off its rung, every body finite.
#[test]
fn per12a_climbs_dry() {
    let (c, _) = climb(dry(), 20.0, None);
    eprintln!(
        "dry: on at {:?} s, top at {:?} s ({:?} s), least holds {}, hand rows up to {:.0} N, at the cap {:.1} % of \
         steps, slip {:.1} mm, hips at {:.2} m, finite {}",
        c.on,
        c.top,
        climbed(&c),
        c.least,
        c.hand_row,
        100.0 * c.capped,
        1e3 * c.slip,
        c.hips,
        c.finite
    );
    assert!(c.finite && c.least >= 3);
    assert!(climbed(&c).is_some_and(|t| (8.0..=14.0).contains(&t)), "{:?}", climbed(&c));
    assert!(c.slip < 0.05);
}

/// PER-12 (b) in the world: icy rungs (the hands' pull-off 45 % lower) and a 15 m/s gust (about 96 N on the torso, away
/// from the ladder): three or four holds at every step, slower than dry, the hands' rows never past their icy cap and
/// no hold lost or slid 40 mm (`docs/decisions.md` §582).
#[test]
fn per12b_climbs_icy_in_a_gust() {
    // 15 m/s on about 0.7 m² of drag area: ½ ρ v² C_d A with ρ 1.225 kg/m³ (the reduced climber's).
    let gust = Newtons::new(0.5 * 1.225 * 15.0 * 15.0 * 0.7);
    let icy = Conditions { wet: 1.0, gust, ..dry() };
    let (c, _) = climb(icy, 40.0, None);
    let (d, _) = climb(dry(), 20.0, None);
    eprintln!(
        "icy: top at {:?} s ({:?} s; dry {:?} s), least holds {}, hand rows up to {:.0} N of {:.0} N, at the cap {:.1} % \
         of steps, slip {:.1} mm, hips at {:.2} m, finite {}",
        c.top,
        climbed(&c),
        climbed(&d),
        c.least,
        c.hand_row,
        pull_off(1.0, 1.0, false).value(),
        100.0 * c.capped,
        1e3 * c.slip,
        c.hips,
        c.finite
    );
    assert!(c.finite && c.least >= 3);
    assert!(climbed(&c).zip(climbed(&d)).is_some_and(|(icy, dry)| icy > 1.5 * dry), "{:?}", climbed(&c));
    assert!(c.hand_row <= pull_off(1.0, 1.0, false).value() + 1e-6 && c.slip < 0.04);
}

/// PER-12 (c) in the world: mid-climb, the rung the right hand holds breaks. Its rows go at once, the other limbs hold
/// on, the hand takes hold of a whole rung beside it and the climb goes on, and every body stays finite for the 3 s after.
#[test]
fn per12c_broken_rung_releases_cleanly() {
    let (c, climbing) = climb(dry(), 9.0, Some(6.0));
    eprintln!(
        "broken at {:?} s: holds {:?}, rows held {}, slip {:.1} mm, finite {}",
        c.broke,
        climbing.law.holds,
        climbing.holding(),
        1e3 * c.slip,
        c.finite
    );
    assert!(c.finite && c.broke.is_some());
    let gone = climbing.law.rungs.iter().position(|whole| !whole).and_then(|k| u32::try_from(k).ok());
    assert!(gone.is_some() && !climbing.law.holds.contains(&gone), "{:?}", climbing.law.holds);
    assert!(climbing.law.holds[0] > gone && climbing.holding() >= 3, "{gone:?}: {:?}", climbing.law.holds);
    assert!(c.slip < 0.05);
}

/// PER-21 (b): ten climbs of the 4 m ladder on a crane swaying 0.5 m/s² at 0.5 Hz, toward and away from the climber and
/// across, from five moments of the sway each, the assist on for half of them: every one reaches the top on three or
/// four holds, and with the assist off no hand's row passes its cap (§638).
#[test]
fn per21b_climbs_a_swaying_crane() {
    std::thread::scope(|scope| {
        for i in 0..10_u32 {
            scope.spawn(move || {
                let way = if i % 2 == 0 { DVec3::X } else { DVec3::Z };
                let phase = f64::from(i / 2) * core::f64::consts::TAU / 5.0;
                let assist = (i / 2) % 2 == 0;
                let conditions = Conditions { assist, ..dry() };
                let (c, _) = climb_on(conditions, 15.0, None, Some(Sway { way, accel: 0.5, hertz: 0.5, phase }));
                eprintln!(
                    "swaying along {way} from {phase:.1} rad, assist {assist}: up in {:?} s, least holds {}, a hand to \
                     {:.0} N, slip {:.1} mm, swung {:.3} m",
                    climbed(&c),
                    c.least,
                    c.hand_row,
                    1e3 * c.slip,
                    c.swung
                );
                // 0.5 m/s² at 0.5 Hz swings it 51 mm either way of its middle.
                assert!(c.swung > 0.05, "{way} {phase}: {}", c.swung);
                let cap = pull_off(1.0, 0.0, assist).value();
                assert!(c.finite && c.top.is_some() && c.least >= 3, "{way} {phase} {assist}");
                assert!(c.hand_row <= cap + 1e-6 && c.slip < 0.05, "{way} {phase} {assist}: {}", c.hand_row);
            });
        }
    });
}

/// Six seconds up the ladder a stroke stops the climber's heart: no limb holds a rung any more, and they lie at its foot.
#[test]
fn one_knocked_out_falls_off() {
    let (mut world, mut person) = standing_on(DVec3::Y);
    stand(&mut world, &mut person, 120);
    let (length, _) = person.layout().sole();
    let ahead = 0.6 * (length.value() - person.layout().heel_behind_ankle().value());
    let ladder = ladder(&mut world, ahead + STAND_BACK);
    for _ in 0..240 {
        let mut posture = person.standing_posture(&world, DVec3::X);
        person.reach_for_ladder(&world, &ladder, &mut posture);
        person.hold(&mut world, &posture);
        world.step();
    }
    let conditions = Conditions { weight: Newtons::new(WEIGHT), wet: 0.0, gust: Newtons::new(0.0), assist: false };
    let mut climbing = person.grip_ladder(&mut world, ladder, conditions).expect("grip");
    let mut hips = [0.0; 2];
    for (high, seconds) in hips.iter_mut().zip([6, 3]) {
        for _ in 0..240 * seconds {
            let posture = person.climbing_posture(&mut world, &mut climbing);
            person.hold(&mut world, &posture);
            world.step();
        }
        *high = person.body(Segment::Pelvis).and_then(|b| world.pose(b)).expect("hips").position.y;
        person.put_out(kn_person_balance::fall::GOOD);
    }
    println!("{hips:.2?} m, {} limbs", climbing.holding());
    assert!(hips[0] > 1.8 && hips[1] < 0.6 && climbing.holding() == 0, "{hips:?}");
}
