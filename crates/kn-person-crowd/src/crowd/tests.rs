//! PER-08's crowd part: 1,000 kinematic and 10,000 statistical people with a moving player forcing crossings
//! between all four levels; every crossing seamless; the same hash on 1 and 10 threads and for the same seed.

use std::time::Instant;

use kn_math::{DVec3, det};

use super::{BREADTH, Crowd, Handoff, Transition};
use crate::lod::{Lod, LodPolicy};
use crate::routes::{Route, scatter};

/// Rolling ground, up to 2 m high.
fn ground(x: f64, z: f64) -> f64 {
    2.0 * det::sin(x / 50.0) * det::cos(z / 70.0)
}

/// Rings about the start of radius 70–270 m (a town square's streets), and 200 straight streets 0.5–5 km out.
fn town() -> (Vec<Route>, usize) {
    let mut routes = Vec::new();
    for k in 0..6_u32 {
        let r = 70.0 + 40.0 * f64::from(k);
        let pts: Vec<DVec3> = (0..=48_u32)
            .map(|j| {
                let a = 2.0 * core::f64::consts::PI * f64::from(j) / 48.0;
                DVec3::new(r * det::cos(a), 0.0, r * det::sin(a))
            })
            .collect();
        routes.extend(Route::new(&pts));
    }
    let near = routes.len();
    for k in 0..200_u32 {
        let a = 2.0 * core::f64::consts::PI * f64::from(k) / 200.0;
        let r = 500.0 + 4_500.0 * f64::from(k % 10) / 10.0;
        let c = DVec3::new(r * det::cos(a), 0.0, r * det::sin(a));
        let along = DVec3::new(-det::sin(a), 0.0, det::cos(a)) * 400.0;
        routes.extend(Route::new(&[c - along, c + along]));
    }
    (routes, near)
}

/// A crowd of 1,000 people on the rings and 10,000 on the far streets.
fn crowd(seed: u64) -> Crowd {
    let (routes, near) = town();
    let (rings, far) = routes.split_at(near);
    let mut plans = scatter(seed, 1_000, rings);
    let mut out = scatter(seed ^ 0x5eed, 10_000, far);
    for p in &mut out {
        p.route += near;
    }
    plans.append(&mut out);
    Crowd::new(routes, &plans, LodPolicy::DESIGN)
}

/// The test's stand-in for `kn-couple-person`: full and reduced people walk on at their handed-over velocity.
fn carry_bodies(c: &mut Crowd) {
    let h = 1.0 / 30.0;
    for i in 0..u32::try_from(c.len()).unwrap_or(0) {
        let id = super::AgentId(i);
        if matches!(c.lod(id), Some(Lod::Full | Lod::Reduced))
            && let Some(s) = c.state(id, &ground)
        {
            let mut p = s.position + s.velocity * h;
            p.y = ground(p.x, p.z);
            c.report(id, Handoff { position: p, ..s });
        }
    }
}

/// Runs `ticks` ticks with the player walking +x at 3 m/s from the centre; returns every crossing.
fn run(c: &mut Crowd, ticks: u32) -> Vec<Transition> {
    let mut changes = Vec::new();
    for k in 0..ticks {
        let observer = DVec3::new(3.0 * f64::from(k) / 30.0, 0.0, 0.0);
        carry_bodies(c);
        c.tick(observer, &ground, &mut changes);
    }
    changes
}

/// The phase difference on the circle.
fn phase_gap(a: f64, b: f64) -> f64 {
    let d = (a - b).abs();
    d.min(1.0 - d)
}

/// PER-08 (crowd): every crossing in a minute of a moving player is continuous within 5 mm in position (in fact
/// to rounding), and exactly in velocity and gait phase; crossings happen between every pair of adjacent levels.
#[test]
fn per_08_crossings_are_seamless() {
    let mut c = crowd(1);
    let start = Instant::now();
    let changes = run(&mut c, 1_800);
    let ms = start.elapsed().as_secs_f64() * 1e3 / 1_800.0;
    let mut worst: [f64; 3] = [0.0; 3];
    let mut kinds = std::collections::BTreeMap::new();
    for t in &changes {
        worst[0] = worst[0].max((t.after.position - t.before.position).length());
        worst[1] = worst[1].max((t.after.velocity - t.before.velocity).length());
        worst[2] = worst[2].max(phase_gap(t.after.phase, t.before.phase));
        *kinds.entry((t.from, t.to)).or_insert(0_u32) += 1;
    }
    eprintln!("{} crossings {kinds:?}", changes.len());
    eprintln!(
        "worst seam: {:.2e} m, {:.2e} m/s, phase {:.2e}; {ms:.3} ms a tick; levels {:?}",
        worst[0],
        worst[1],
        worst[2],
        c.counts()
    );
    // The design asks under 5 mm; the copy and the drift give rounding alone.
    assert!(worst[0] < 1e-9, "{worst:?}");
    assert!(worst[1] < 1e-9 && worst[2] < 1e-12);
    for pair in [
        (Lod::Statistical, Lod::Kinematic),
        (Lod::Kinematic, Lod::Statistical),
        (Lod::Kinematic, Lod::Reduced),
        (Lod::Reduced, Lod::Kinematic),
        (Lod::Reduced, Lod::Full),
        (Lod::Full, Lod::Reduced),
    ] {
        assert!(kinds.get(&pair).copied().unwrap_or(0) > 0, "no {pair:?}");
    }
    let [full, ..] = c.counts();
    assert!(full <= 6);
}

/// PER-08 (crowd): the same seed gives the same hash, on one thread and on ten; another seed does not.
#[test]
fn per_08_same_on_any_thread_count() {
    let hash_on = |threads: usize, seed: u64| {
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().unwrap_or_else(|e| panic!("{e}"));
        pool.install(|| {
            let mut c = crowd(seed);
            let changes = run(&mut c, 600);
            (c.hash(), changes.len(), c.counts())
        })
    };
    let one = hash_on(1, 7);
    let ten = hash_on(10, 7);
    let again = hash_on(4, 7);
    eprintln!("1 thread {one:?}, 10 threads {ten:?}");
    assert_eq!(one, ten);
    assert_eq!(one, again);
    assert_ne!(one.0, hash_on(4, 8).0);
}

/// The kinematic tier keeps to its schedule on open ground: a lone walker stays within a metre of the scheduled
/// point, at the schedule's speed.
#[test]
fn a_lone_walker_keeps_to_schedule() {
    let route =
        Route::new(&[DVec3::new(100.0, 0.0, 0.0), DVec3::new(400.0, 0.0, 0.0)]).unwrap_or_else(|| unreachable!());
    let mut plans = scatter(3, 1, core::slice::from_ref(&route));
    plans[0].schedule.offset = 0.0;
    plans[0].schedule.away = 1_000.0;
    let mut c = Crowd::new(vec![route.clone()], &plans, LodPolicy::DESIGN);
    let flat = |_: f64, _: f64| 0.0;
    let mut changes = Vec::new();
    for _ in 0..1_200 {
        c.tick(DVec3::new(100.0, 0.0, 200.0), &flat, &mut changes);
    }
    let s = c.state(super::AgentId(0), &flat).unwrap_or_default();
    let (aim, v) = plans[0].at(&route, c.time());
    eprintln!(
        "after 40 s: {:.3} m off the schedule, {:.3} m/s against {:.3}",
        (s.position - aim).length(),
        s.velocity.length(),
        v.length()
    );
    assert_eq!(c.lod(super::AgentId(0)), Some(Lod::Kinematic));
    assert!((s.position - aim).length() < 1.0 && (s.velocity.length() - v.length()).abs() < 0.05);
}

/// Twelve people whose schedules have them all wait on one spot at a street's end stand apart there all the same, and
/// those who take a body do so with room about them, though the stand-in for the bodies never moves aside.
#[test]
fn nobody_stands_in_anybody_else() {
    let flat = |_: f64, _: f64| 0.0;
    let street = Route::new(&[DVec3::new(60.0, 0.0, 0.0), DVec3::ZERO]).unwrap_or_else(|| unreachable!());
    let mut plans = scatter(5, 12, core::slice::from_ref(&street));
    for p in &mut plans {
        p.schedule.offset = 80.0;
        p.schedule.away = 1_000.0;
        p.side = 0.0;
    }
    let mut c = Crowd::new(vec![street], &plans, LodPolicy::DESIGN);
    let at = |c: &Crowd| -> Vec<_> {
        let people = (0..12).map(super::AgentId);
        people.filter_map(|id| Some((id, c.lod(id)?, c.state(id, &flat)?.position))).collect()
    };
    let mut bodies = 0;
    for tick in 0..300 {
        let mut changes = Vec::new();
        c.tick(DVec3::new(2.0, 0.0, 2.0), &flat, &mut changes);
        let all = at(&c);
        for t in changes.iter().filter(|t| matches!(t.to, Lod::Full | Lod::Reduced)) {
            bodies += 1;
            for (id, lod, p) in &all {
                let apart = (*p - t.after.position).length();
                assert!(
                    *id == t.id || matches!(lod, Lod::Kinematic | Lod::Statistical) || apart > BREADTH - 0.011,
                    "tick {tick}: {:?} takes a body {apart} m from {id:?}",
                    t.id
                );
            }
        }
    }
    let all = at(&c);
    let embodied = |lod: Lod| matches!(lod, Lod::Full | Lod::Reduced);
    let nearest = |which: &dyn Fn(Lod, Lod) -> bool| {
        let pairs = all.iter().flat_map(|a| all.iter().filter(move |b| b.0 > a.0).map(move |b| (a, b)));
        pairs.filter(|(a, b)| which(a.1, b.1)).map(|(a, b)| (a.2 - b.2).length()).fold(f64::INFINITY, f64::min)
    };
    let (between, others) =
        (nearest(&|a, b| embodied(a) && embodied(b)), nearest(&|a, b| !embodied(a) || !embodied(b)));
    let farthest = all.iter().map(|a| a.2.length()).fold(0.0, f64::max);
    eprintln!(
        "{bodies} bodies; nearest {between:.3} m, one without {others:.3}, farthest {farthest:.2} from the spot; {:?}",
        c.counts()
    );
    // One left among eleven who never step aside, as these stand-ins do not, has no room, and so no body: but is on
    // nobody's spot.
    assert!(bodies >= 11 && between > BREADTH - 0.011 && others > 0.5 * BREADTH && farthest < 2.5);
}
