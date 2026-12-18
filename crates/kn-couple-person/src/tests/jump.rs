//! PER-06 (a) in the world: landing a 1.5 m drop.

use kn_math::DVec3;
use kn_person_balance::fall::State;
use kn_person_body::{Build, Joint, Layout, Segment};
use kn_physics::{Pose, Settings, World};

use super::floor;
use crate::Person;

/// What came of a drop.
#[derive(Debug)]
pub(super) struct Dropped {
    /// The machine's states in the order it took them, each with the time it was entered, s.
    pub(super) states: Vec<(State, f64)>,
    /// The centre of mass's fastest downward speed before touchdown, m/s.
    pub(super) impact: f64,
    /// The pelvis's lowest height over its standing height, after touchdown.
    pub(super) lowest: f64,
    /// The knees' deepest flexion after touchdown, degrees.
    pub(super) knees: f64,
    /// Whether anything but the feet touched the ground.
    pub(super) touched: bool,
}

/// Drops the reference person from rest with the soles `height` m over the floor, and watches `seconds`.
pub(super) fn drop_from(height: f64, seconds: f64, substeps: usize, trace: bool) -> Dropped {
    let mut world = World::new(Settings { substeps, ..Settings::default() });
    let layout = Layout::standing(Build::REFERENCE);
    let mut person = Person::spawn(&mut world, layout, Pose::at(DVec3::ZERO), DVec3::Y, 1).expect("spawn");
    let lift = person.layout().joint(Joint::AnkleLeft).map_or(0.0, |p| p.anchor.y);
    let ankles = person.ankles(&world).expect("ankles");
    let ground = ankles.y - lift - height;
    floor(&mut world, ankles - DVec3::Y * (lift + height), DVec3::Y);
    let pelvis = person.body(Segment::Pelvis).expect("pelvis");
    // The pelvis's height over the floor when standing on it.
    let standing = world.pose(pelvis).expect("pose").position.y - height - ground;
    let rate = 1.0 / world.settings().step.value();
    let mut out =
        Dropped { states: vec![(person.fall_state(), 0.0)], impact: 0.0, lowest: 1.0, knees: 0.0, touched: false };
    let mut down = false;
    for n in 1..=(0_u32..).find(|n| f64::from(*n) >= seconds * rate).unwrap_or(0) {
        let posture = person.balance_posture(&world, DVec3::X);
        person.hold(&mut world, &posture);
        world.step();
        let t = f64::from(n) / rate;
        let state = person.fall_state();
        if out.states.last().is_none_or(|(s, _)| *s != state) {
            out.states.push((state, t));
        }
        let feet = [Segment::FootLeft, Segment::FootRight].iter().any(|f| person.ground_under(&world, *f).is_some());
        if !feet && !down {
            out.impact = out.impact.max(-person.centre_of_mass(&world).1.y);
        }
        down |= feet;
        if down {
            let p = world.pose(pelvis).expect("pose").position.y - ground;
            out.lowest = out.lowest.min(p / standing);
            let k = [Joint::KneeLeft, Joint::KneeRight]
                .map(|j| person.neutral_flexion(&world, j).unwrap_or(0.0).to_degrees());
            out.knees = out.knees.max(k[0]).max(k[1]);
            for s in Segment::ALL {
                if matches!(s, Segment::FootLeft | Segment::FootRight) {
                    continue;
                }
                let mut v = Vec::new();
                world.touches(person.body(s).expect("segment"), &mut v);
                let hit = v.iter().any(|c| !Segment::ALL.iter().any(|g| person.body(*g) == Some(c.other)));
                if trace && hit && !out.touched {
                    eprintln!("t {t:.3} {s:?} touches the ground");
                }
                out.touched |= hit;
            }
            if trace && n % 6 == 0 {
                let a = [Joint::AnkleLeft, Joint::KneeLeft, Joint::HipLeft]
                    .map(|j| person.neutral_flexion(&world, j).unwrap_or(0.0).to_degrees());
                let (c, v) = person.centre_of_mass(&world);
                eprintln!(
                    "t {t:.3} {state:?} pelvis {:.2} ankle {:.0} knee {:.0} hip {:.0} com x {:.3} v ({:.2}, {:.2})",
                    p / standing,
                    a[0],
                    a[1],
                    a[2],
                    c.x,
                    v.x,
                    v.y
                );
            }
        }
    }
    out
}

/// PER-06 (a): a 1.5 m drop (5.42 m/s at touchdown) lands on knees that flex and absorb it, without falling: the
/// machine never leaves standing for a fall, the knees bend past 30° (estimate of a flexed landing), and nothing but
/// the feet touches the ground.
///
/// Landed by [`crate::land`] (`docs/decisions.md` §404): crouched in the air, the knees bent at touchdown, then
/// giving under a ground force of a few body weights.
#[test]
fn per06a_landing_a_one_and_a_half_metre_drop() {
    let r = drop_from(1.5, 3.0, Settings::default().substeps, false);
    eprintln!("1.5 m: {r:?}");
    assert!((r.impact - 5.42).abs() < 0.1, "{r:?}");
    assert!(!r.states.iter().any(|(s, _)| *s == State::Falling), "{r:?}");
    assert!(r.knees > 30.0, "{r:?}");
    assert!(!r.touched, "{r:?}");
}

/// The drop's harness reaches the design's touchdown speed: 1.5 m from rest is 5.42 m/s.
#[test]
fn per06a_drop_reaches_its_touchdown_speed() {
    let r = drop_from(1.5, 0.6, Settings::default().substeps, false);
    assert!((r.impact - 5.42).abs() < 0.1, "{r:?}");
}
