//! C1, small: four pickups spaced round one lane, so that together they stop on the asphalt and drive onto the gravel
//! and the snow within the first seven seconds. The laps are the bench's (`examples/c1.rs`).

use kn_terrain_world::GRAVITY;

use super::drive::Phase;
use super::scene::{Reading, Scene, determinism};
use super::vehicle::MASS;
use crate::terrain::mud::SPEED;

/// The sums over a steady stretch of a pickup's frames: how many, its speed, its tyres' loads, thrusts and compaction
/// resistances, and their least and greatest sinkage.
#[derive(Debug)]
struct Stretch {
    n: f64,
    speed: f64,
    loads: f64,
    thrust: f64,
    resist: f64,
    sunk: (f64, f64),
}

impl Stretch {
    fn new() -> Self {
        Self { n: 0.0, speed: 0.0, loads: 0.0, thrust: 0.0, resist: 0.0, sunk: (f64::INFINITY, 0.0) }
    }

    fn add(&mut self, r: &Reading) {
        self.n += 1.0;
        self.speed += r.speed;
        self.loads += r.loads.iter().sum::<f64>();
        self.thrust += r.thrust.iter().sum::<f64>();
        self.resist += r.resist.iter().map(|c| c.abs()).sum::<f64>();
        self.sunk = r.sinkage.iter().fold(self.sunk, |(lo, hi), z| (lo.min(*z), hi.max(*z)));
    }
}

/// The first pickup brakes to its stop line on the asphalt and waits there on its brakes, its four tyres carrying its
/// weight; another crosses from the clay onto the snow and a third onto the gravel, where each holds its speed, its
/// tyres carrying its weight and pulling what pressing their ruts takes (at a steady speed the forces sum to nothing,
/// Newton's second law; Wong, *Theory of Ground Vehicles*, 4th ed., 2008, ch. 3), standing on the loam under the 15 cm
/// of snow and a few centimetres deep in the gravel. Every tick of soil stays accounted for, and the site hashes alike
/// on one thread and on many.
#[test]
fn c1_pickups_stop_on_the_asphalt_and_hold_their_speed_on_gravel_and_snow() {
    let Some(mut scene) = Scene::with(1, &[0], 4) else { panic!("the pickups were not built") };
    let (mut held, mut snow, mut gravel) = (Stretch::new(), Stretch::new(), Stretch::new());
    let mut stood = (f64::INFINITY, f64::NEG_INFINITY);
    for _ in 0..410 {
        let _ = scene.frame();
        let all = scene.readings();
        if matches!(all[0].phase, Phase::Holding(t) if t > 0.75) {
            held.add(&all[0]);
            stood = (stood.0.min(all[0].at.x), stood.1.max(all[0].at.x));
        }
        // Clear of the edges by a wheelbase and more, once their ride has settled from crossing them.
        if (129.0..140.0).contains(&all[1].at.x) {
            snow.add(&all[1]);
        }
        if (60.0..70.0).contains(&all[3].at.x) {
            gravel.add(&all[3]);
        }
    }
    let weight = MASS * GRAVITY;
    eprintln!("held {held:?} over {stood:?}\nsnow {snow:?}\ngravel {gravel:?}\nweight {weight}");
    assert!(held.n > 40.0 && snow.n > 60.0 && gravel.n > 60.0, "not all came to their places");
    assert!((held.loads / held.n - weight).abs() < 0.02 * weight, "held {} N", held.loads / held.n);
    assert!((stood.0 - 40.0).abs() < 0.1 && stood.1 - stood.0 < 0.02, "stood from {} to {} m", stood.0, stood.1);
    for (on, s, (least, most)) in [("snow", &snow, (0.15, 0.25)), ("gravel", &gravel, (0.02, 0.06))] {
        assert!((s.speed / s.n - SPEED).abs() < 0.02 * SPEED, "{} m/s on {on}", s.speed / s.n);
        // The rear tyres' loads swing by 6 % as each cell of the front ones' ruts passes under them, and a frame reads them every fourth step.
        assert!((s.loads / s.n - weight).abs() < 0.03 * weight, "carried {} N on {on}", s.loads / s.n);
        let (pull, drag) = (s.thrust / s.n, s.resist / s.n);
        assert!(drag > 500.0 && (pull - drag).abs() < 0.05 * drag, "pull {pull} N against {drag} N on {on}");
        assert!(s.sunk.0 > least && s.sunk.1 < most, "sank {:?} m on {on}", s.sunk);
    }
    assert!(scene.site.balanced());
    let (wide, one) = determinism(&[0], 4, 8);
    assert!(wide.is_some() && wide == one, "{wide:?} against {one:?}");
}

/// Pickups on their own engines, their drivers a hand on the governor's lever. The one on the snow holds its speed as
/// the one on ideal motors does: its tyres pull what pressing their ruts takes, and the axles together pass on the
/// turbine's power less the drag of the box's open packs. The one that stops on the asphalt stands against its idling
/// engine on its brakes, pulls away, catches up with its place on the lane and settles at its speed again.
#[test]
fn c1_pickups_hold_stop_and_pull_away_on_their_own_engines() {
    let mut scene = Scene::powered(1, &[0], 2).unwrap();
    let mut snow = Stretch::new();
    let (mut into, mut out, mut slip) = (0.0, 0.0, 0.0);
    let (mut crept, mut again) = (0.0_f64, 0.0);
    for f in 0..900 {
        let _ = scene.frame();
        let all = scene.readings();
        if matches!(all[0].phase, Phase::Holding(t) if t > 0.75) {
            crept = crept.max(all[0].speed.abs());
        }
        if f >= 780 {
            again += all[0].speed / 120.0;
        }
        if (480..600).contains(&f) {
            snow.add(&all[1]);
            let p = all[1].power.unwrap();
            let [i, o] = p.powers();
            into += i;
            out += o;
            slip += 1.0 - p.turbine.0 / p.engine;
        }
    }
    let (speed, pull, drag, slip) = (snow.speed / snow.n, snow.thrust / snow.n, snow.resist / snow.n, slip / snow.n);
    eprintln!("{speed} m/s, {pull} N against {drag} N, {into} W in, {out} W out, slip {slip}, {crept}, {again}");
    assert!((speed - SPEED).abs() < 0.02 * SPEED, "{speed} m/s");
    assert!(drag > 1000.0 && (pull - drag).abs() < 0.05 * drag, "pull {pull} N against {drag} N");
    assert!((0.75..1.0).contains(&(out / into)), "{out} of {into} W");
    assert!((0.0..0.1).contains(&slip), "the converter slips {slip}");
    assert!(crept < 0.05, "crept at {crept} m/s on its brakes");
    assert!((again - SPEED).abs() < 0.05 * SPEED, "came back to {again} m/s");
}
