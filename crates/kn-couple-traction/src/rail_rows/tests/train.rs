//! RL-06 (`rail.md` §8) on a short train: test wagons (`wagon.rs`) on `kn_rail`'s flanged 1:40 wheels, coupled by
//! AAR knuckles with `rail.md` §5.2's draft gear.
//! - **Grade hold:** stopped on a 2 % grade with only the leading wagon's brakes on, the train hangs on it: each
//!   coupler carries the grade's pull on the wagons behind it, `(N − k) M g sin θ` (statics), within 1 %, and no wagon
//!   creeps 0.5 mm in 60 s.
//! - **Through a crossover:** coasting at 40 km/h off straight track through a 1:9 turnout's reverse route and straight
//!   on through its mate's (an S of two 190 m curves, `rail.md` §6.2, with no easement), every wheelset follows the
//!   route, no wheel climbs (each wheel's `Y/Q`, of its forces' 2 m sliding means, against Nadal's limit, EN 14363 (2016,
//!   §7.6) as §319 has it, where it carries 0.4 of its standing load or more, the least that standard lets a wheel
//!   keep: the wagons have no springs and stand in a curve on two wheels of four, the others brushing the rail, §510), no wheelset rides past its flange, and no knuckle shears.

use kn_align::{Piece, Plan, Pose as Place};
use kn_math::DVec3;
use kn_physics::{BodyId, Settings, World};
use kn_rail::coupler::{Draft, Knuckle, TYPE_E};
use kn_rail::creep::{Adhesion, Railhead};
use kn_rail::derail::climb::nadal;
use kn_rail::table::ContactTable;
use kn_rail_network::{Edge, EdgeEnd, EdgeId, End, Network, SwitchState};
use kn_units::{Meters, NewtonMeters, Newtons, NewtonsPerMeter, Radians, RadiansPerMeter};

use super::climb::table;
use super::wagon::{BODY, SET, add};
use crate::{Coupler, Hitch, Rails, Wheelset};

/// The wagons' centres' spacing: 12 m decks with their knuckles' pivots a metre apart.
const PITCH: f64 = 14.0;
/// A knuckle pair's free slack each way (`rail.md` §5.2: 12–38 mm a pair).
const SLACK: f64 = 0.025;
/// The shank: a steel bar 150 by 120 mm over 0.6 m, `E A / L` with `E` 210 GPa.
const SHANK: f64 = 210.0e9 * 0.15 * 0.12 / 0.6;
const STEP: f64 = 1.0 / 240.0;

/// A wheel's standing load: a quarter of the wagon's weight.
const STANDING: f64 = (BODY + 2.0 * SET) * 9.81 / 4.0;
/// The share of it a wheel must carry for its `Y/Q` to be judged (EN 14363's limit of 0.6 on a wheel's unloading).
const CARRIES: f64 = 0.4;

struct Train {
    world: World,
    decks: Vec<BodyId>,
    sets: Vec<Wheelset>,
    couplers: Vec<Coupler>,
    network: Network,
    table: ContactTable,
    head: Adhesion,
    flange: Adhesion,
}

/// `count` wagons along `edge` of `network`, the leading one's middle at `front`, the rest behind it down the edge,
/// rolling up it at `speed`, coupled in a train.
fn train((network, edge): (Network, EdgeId), front: f64, count: u32, speed: f64) -> Train {
    let table = table();
    let lift = table.at(Meters::new(0.0)).lift.value();
    let mut world = World::new(Settings::default());
    let (mut decks, mut sets) = (Vec::new(), Vec::new());
    for k in 0..count {
        let mid = front - f64::from(k) * PITCH;
        let (deck, mut two) = add(&mut world, (&network, edge), mid, (0.0, 0.0), (speed, lift));
        decks.push(deck);
        sets.append(&mut two);
    }
    let gear =
        Draft { preload: Newtons::new(100e3), solid: Newtons::new(2.0e6), stroke: Meters::new(0.082), returned: 0.30 };
    let knuckle = Knuckle { slack: Meters::new(SLACK), gear, shear: TYPE_E };
    let reach = 0.5 * (PITCH - 1.0);
    let couplers = decks
        .windows(2)
        .map(|pair| {
            let (ahead, behind) = (pair[0], pair[1]);
            let ends =
                [Hitch { body: behind, point: DVec3::X * reach }, Hitch { body: ahead, point: DVec3::X * -reach }];
            Coupler::new(&mut world, ends, knuckle, NewtonsPerMeter::new(SHANK)).unwrap()
        })
        .collect();
    let (head, flange) = (Railhead::Dry.adhesion(), Railhead::FlangeDry.adhesion());
    Train { world, decks, sets, couplers, network, table, head, flange }
}

impl Train {
    fn step(&mut self) {
        let rails = Rails { network: &self.network, table: &self.table, head: self.head, flange: self.flange };
        for s in &mut self.sets {
            assert!(s.prepare(&mut self.world, &rails));
        }
        for c in &mut self.couplers {
            assert!(c.prepare(&mut self.world));
        }
        self.world.step();
        for s in &mut self.sets {
            s.finish(&self.world);
        }
        for c in &mut self.couplers {
            c.finish(&self.world);
        }
    }

    fn places(&self) -> Vec<DVec3> {
        self.decks.iter().map(|&d| self.world.pose(d).unwrap().position).collect()
    }
}

fn edge(network: &mut Network, start: (f64, f64, f64), pieces: &[Piece], grade: f64) -> EdgeId {
    let pose = Place { x: Meters::new(start.0), z: Meters::new(start.1), heading: Radians::new(start.2) };
    let plan = Plan::new(pose, pieces).unwrap();
    network.add(Edge::level(plan, Meters::new(0.0), grade, Meters::new(1.435)).unwrap())
}

#[expect(clippy::as_conversions, reason = "test arithmetic: a whole count of steps from seconds")]
fn steps(seconds: f64) -> u32 {
    libm::round(seconds / STEP) as u32
}

#[test]
fn a_train_hangs_on_its_leading_wagons_brakes_on_a_two_percent_grade() {
    let (grade, count) = (0.02, 5);
    let mut network = Network::new();
    let up = edge(&mut network, (0.0, 0.0, 0.0), &[Piece::Line { length: Meters::new(200.0) }], grade);
    let mut t = train((network, up), 100.0, count, 0.0);
    // The grade's pull on the whole train is 22 kN; the leading wagon's brakes hold 20 kN m a wheelset, 87 kN at its
    // rims, and its wheels grip 77 kN on dry rail.
    for s in t.sets.iter_mut().take(2) {
        s.set_brake(NewtonMeters::new(20_000.0));
    }
    // The slack runs in and the gear settles.
    for _ in 0..steps(10.0) {
        t.step();
    }
    let start = t.places();
    for _ in 0..steps(60.0) {
        t.step();
    }
    let g = t.world.settings().gravity.length();
    let pull = (BODY + 2.0 * SET) * g * grade / libm::sqrt(1.0 + grade * grade);
    for (k, c) in t.couplers.iter().enumerate() {
        let behind = f64::from(count) - 1.0 - f64::from(u32::try_from(k).unwrap());
        let (force, hand) = (c.pull().value(), behind * pull);
        eprintln!("coupler {k}: {force:.1} N against {hand:.1} N");
        assert!((force - hand).abs() < 0.01 * hand, "coupler {k} carries {force} N against {hand} N");
    }
    let creep = t.places().iter().zip(&start).map(|(a, b)| (*a - *b).length()).fold(0.0, f64::max);
    eprintln!("the most any wagon crept in 60 s: {:.4} mm", creep * 1e3);
    assert!(creep < 0.5e-3, "a wagon crept {creep} m");
}

/// The approach, and a crossover's two 1:9 turnouts back to back: the reverse route curves off at 190 m for 30 m, runs
/// straight 15 m, curves back as much and runs on straight.
fn crossover() -> (Network, EdgeId, EdgeId) {
    let (approach_length, lead) = (70.0, 30.0);
    let mut network = Network::new();
    let line = |length: f64| Piece::Line { length: Meters::new(length) };
    let arc = |curvature: f64| Piece::Arc { length: Meters::new(lead), curvature: RadiansPerMeter::new(curvature) };
    let approach = edge(&mut network, (0.0, 0.0, 0.0), &[line(approach_length)], 0.0);
    let normal = edge(&mut network, (approach_length, 0.0, 0.0), &[line(200.0)], 0.0);
    let s = [arc(1.0 / 190.0), line(15.0), arc(-1.0 / 190.0), line(150.0)];
    let reverse = edge(&mut network, (approach_length, 0.0, 0.0), &s, 0.0);
    let at = |edge, end| EdgeEnd { edge, end };
    let switch = network.turnout(at(approach, End::Finish), at(normal, End::Start), at(reverse, End::Start));
    network.throw(switch, SwitchState::Reverse);
    (network, approach, reverse)
}

/// Each wheel's `Y/Q` at its worst, over a step and of its forces' 2 m sliding means, and each wheelset's widest shift.
struct Watch {
    window: usize,
    /// Each wheel's forces over the window, sideways towards its flange and up.
    recent: Vec<Vec<[f64; 2]>>,
    sliding: f64,
    worst: f64,
    reach: f64,
}

impl Watch {
    fn look(&mut self, t: &Train) {
        for (i, s) in t.sets.iter().enumerate() {
            let f = t.network.edge(s.cursor().edge).unwrap().frame(s.cursor().station);
            let (lateral, up) = (DVec3::from(f.lateral), DVec3::from(f.up));
            for (k, (side, push)) in [1.0, -1.0].into_iter().zip(s.pushes()).enumerate() {
                let force = [-side * push.dot(lateral), push.dot(up)];
                self.worst = self.worst.max(force[0] / force[1].max(1e3));
                let last = &mut self.recent[2 * i + k];
                last.push(force);
                if last.len() > self.window {
                    last.remove(0);
                }
                if last.len() == self.window {
                    let [y, q] = last.iter().fold([0.0; 2], |s, f| [s[0] + f[0], s[1] + f[1]]);
                    if q > CARRIES * STANDING * f64::from(u32::try_from(last.len()).unwrap()) {
                        self.sliding = self.sliding.max(y / q);
                    }
                }
            }
            let centre = DVec3::from(f.position.map(Meters::value));
            let shift = (t.world.pose(s.axle().body).unwrap().position - centre).dot(lateral);
            self.reach = self.reach.max(shift.abs());
        }
    }
}

#[test]
#[expect(clippy::as_conversions, reason = "a window's length as a count")]
fn a_train_runs_through_a_crossover_at_forty() {
    let speed = 40.0 / 3.6;
    let (network, approach, reverse) = crossover();
    let mut t = train((network, approach), 60.0, 4, speed);
    let leap = t.table.entries().iter().find(|e| e.left.angle.value() > 1.0).map_or(0.0, |e| e.shift.value());
    let limit = nadal(Radians::new(70f64.to_radians()), t.flange.friction);
    let window = libm::ceil(2.0 / (speed * STEP)) as usize;
    let mut watch = Watch { window, recent: vec![Vec::new(); 2 * t.sets.len()], sliding: 0.0, worst: 0.0, reach: 0.0 };
    loop {
        t.step();
        watch.look(&t);
        let rear = t.sets.last().unwrap().cursor();
        if rear.edge == reverse && rear.station.value() > 90.0 {
            break;
        }
    }
    let speed_now = t.world.velocity(t.decks[0]).unwrap().0.length();
    eprintln!(
        "Y/Q at worst {:.3}, over 2 m {:.3} against Nadal {limit:.3}; widest shift {:.4} m against the flange's {leap:.4} \
         m; {speed_now:.2} m/s at the end",
        watch.worst, watch.sliding, watch.reach
    );
    assert!(t.sets.iter().all(|s| s.cursor().edge == reverse), "a wheelset left the reverse route");
    assert!(t.couplers.iter().all(|c| !c.broken()), "a knuckle sheared");
    assert!(watch.sliding < limit, "a wheel's Y/Q over 2 m reached {} against Nadal's {limit}", watch.sliding);
    assert!(watch.reach < leap + 0.002, "a wheelset rode {} m out, past its flange at {leap} m", watch.reach);
}
