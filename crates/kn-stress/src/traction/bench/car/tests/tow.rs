//! A car with something on its ball.

use super::super::design::Design;
use super::super::towed::{Aid, Latch, Swings, Towed};
use super::*;
use kn_math::DVec3;

/// Held at `kmh` with `towed` behind and set swinging: its damping, and the reading it ended with.
fn towing(towed: Towed, kmh: f64, steps: u32) -> (Option<f64>, Reading) {
    let mut c =
        Cars::new(Kind::Sedan, Test::Tow { speed: kmh / 3.6, towed, aid: Aid::None, latch: Latch::Shut }).unwrap();
    for _ in 0..steps {
        c.step();
        if c.reading().over {
            break;
        }
    }
    let r = *c.reading();
    (r.pulled.unwrap().damping, r)
}

/// The damping of the same by hand: a car and a trailer as two flat bodies pinned at the ball, each axle's side force its cornering
/// stiffness times its slip angle, its wheels held straight, let go at `kmh` with the trailer turned a hundredth of a radian. `stiff`
/// holds the front, the rear and the trailer's axles' stiffnesses, N/rad.
fn by_hand(d: &Design, [mass, yaw, behind, axle]: [f64; 4], stiff: [f64; 3], kmh: f64) -> Option<f64> {
    let u = kmh / 3.6;
    let (a, b) = ((1.0 - d.front) * d.wheelbase, d.front * d.wheelbase);
    let turns = d.mass * a * b;
    let (h, back) = (b + 0.85, axle - behind);
    let slope = |s: [f64; 8]| {
        let [_, p1, _, p2, v1, r1, v2, r2] = s;
        let front = stiff[0] * (p1 - (v1 + a * r1) / u);
        let rear = stiff[1] * (p1 - (v1 - b * r1) / u);
        let held = stiff[2] * (p2 - (v2 - back * r2) / u);
        let (push, turn) = (front + rear, a * front - b * rear);
        // The ball's side force that keeps the two together there.
        let give = 1.0 / d.mass + h * h / turns + 1.0 / mass + behind * behind / yaw;
        let ball = (held / mass - behind * back * held / yaw - push / d.mass + h * turn / turns) / give;
        [
            v1,
            r1,
            v2,
            r2,
            (push + ball) / d.mass,
            (turn - h * ball) / turns,
            (held - ball) / mass,
            (-back * held - behind * ball) / yaw,
        ]
    };
    let mut s = [0.0, 0.0, -0.01 * behind, 0.01, 0.0, 0.0, 0.0, 0.0];
    let mut swings = Swings::default();
    let dt = 1e-3;
    let on = |s: [f64; 8], k: [f64; 8], h: f64| core::array::from_fn(|i| s[i] + h * k[i]);
    for _ in 0..12_000 {
        let k1 = slope(s);
        let k2 = slope(on(s, k1, 0.5 * dt));
        let k3 = slope(on(s, k2, 0.5 * dt));
        let k4 = slope(on(s, k3, dt));
        s = core::array::from_fn(|i| s[i] + dt / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]));
        swings.add(s[3] - s[1], s[7] - s[5]);
    }
    swings.damping()
}

/// Set swinging by a gust, a trailer swings as two bodies pinned together do, damped less the faster it goes: least with the load at the
/// back, which past 90 km/h or so swings further each time (M. Zanchetta and others' trailer, and what Darling, Tilley and Gao found on theirs:
/// 2009: yaw inertia, the load's place and the axle's matter most).
#[test]
fn a_trailer_swings_as_the_hand_sum_says_and_snakes_with_its_load_behind() {
    let d = Kind::Sedan.design();
    let c =
        Cars::new(Kind::Sedan, Test::Tow { speed: 20.0, towed: Towed::Trailer, aid: Aid::None, latch: Latch::Shut })
            .unwrap();
    let [front, rear] = c.car.learnt().stiff;
    let t = c.car.towed.as_ref().unwrap().tyres().next().unwrap().size();
    let load = kn_units::Newtons::new(0.5 * 1_400.0 * 9.806_65 * 0.952);
    let axle = 2.0 * t.load.cornering_stiffness(load, kn_units::Pascals::new(t.placard.value())).value();
    let jobs = [
        (Towed::Trailer, 60.0),
        (Towed::Trailer, 100.0),
        (Towed::Caravan, 60.0),
        (Towed::Caravan, 100.0),
        (Towed::Tail, 60.0),
        (Towed::Tail, 80.0),
        (Towed::Tail, 100.0),
    ]
    .map(|(t, k)| std::thread::spawn(move || (t, k, towing(t, k, 14 * RATE).0.unwrap())));
    let found = jobs.map(|j| {
        let (t, k, damping) = j.join().unwrap();
        let hand = by_hand(&d, t.weighs(), [front, rear, axle], k).unwrap();
        println!("{t:?} {k}: {damping:.3} by hand {hand:.3}");
        // The hand sum has no pull on the ball, no trail and no relaxing tyre.
        assert!((damping - hand).abs() < 0.06, "{t:?} at {k} km/h: {damping}, {hand} by hand");
        damping
    });
    let [t60, t100, c60, c100, l60, l80, l100] = found;
    assert!(t100 < t60 && c100 < c60 && l100 < l80 && l80 < l60, "{found:?}");
    assert!(c100 < t100 && l100 < 0.0 && l80 > 0.0, "{found:?}");
}

/// Stopped as hard, a trailer with electric brakes takes more of its own stop than on its push, and on bell wire less than half of it.
#[test]
fn its_magnets_brake_it_and_thin_wire_starves_them() {
    let own = |towed: Towed| {
        let mut c =
            Cars::new(Kind::Sedan, Test::Tow { speed: 60.0 / 3.6, towed, aid: Aid::None, latch: Latch::Shut }).unwrap();
        let mut slowed = Vec::new();
        for _ in 0..25 * RATE {
            c.step();
            let r = c.reading();
            if r.time > 15.5 && r.speed > 3.0 {
                let p = r.pulled.unwrap();
                slowed.push((r.time, r.speed, p.brakes, p.magnets.unwrap()));
            }
            if r.over {
                break;
            }
        }
        let ((t0, v0, ..), (t1, v1, _, magnets)) = (slowed[0], *slowed.last().unwrap());
        let brakes = slowed.iter().map(|s| s.2).sum::<f64>() / f64::from(u32::try_from(slowed.len()).unwrap());
        let radius = c.car.towed.as_ref().unwrap().tyres().next().unwrap().size().free.value();
        let slows = (v0 - v1) / (t1 - t0);
        let own = 2.0 * brakes / radius / (1_400.0 * slows);
        println!("{towed:?} slows at {slows:.2} m/s2, its own brakes {own:.2} of its share, {magnets:.2?}");
        own
    };
    let (good, thin) = (own(Towed::Electric), own(Towed::Thin));
    assert!((0.5..1.3).contains(&good) && thin < 0.75 * good, "{good} {thin}");
}

/// Stopped at half a g or so, the trailer stops itself by its own push on the ball: its brakes take most of what slows it (UN R13's overrun
/// brakes give at least half its weight at a push of a tenth), and the two stay in line.
#[test]
fn it_brakes_by_its_own_push() {
    let mut c = Cars::new(
        Kind::Sedan,
        Test::Tow { speed: 60.0 / 3.6, towed: Towed::Trailer, aid: Aid::None, latch: Latch::Shut },
    )
    .unwrap();
    let (mut most, mut slowed) = (0.0_f64, Vec::new());
    for _ in 0..25 * RATE {
        c.step();
        let r = c.reading();
        if r.time > 15.5 && r.speed > 3.0 {
            most = most.max(r.pulled.unwrap().angle.abs());
            slowed.push((r.time, r.speed, r.pulled.unwrap().brakes));
        }
        if r.over {
            break;
        }
    }
    let ((t0, v0, _), (t1, v1, _)) = (slowed[0], *slowed.last().unwrap());
    let slows = (v0 - v1) / (t1 - t0);
    let brakes = slowed.iter().map(|s| s.2).sum::<f64>() / f64::from(u32::try_from(slowed.len()).unwrap());
    let radius = c.car.towed.as_ref().unwrap().tyres().next().unwrap().size().free.value();
    let own = 2.0 * brakes / radius / (1_400.0 * slows);
    println!("slows at {slows:.2} m/s2, the trailer's own brakes {own:.2} of its share, {most:.4} rad bent");
    assert!(c.reading().over && slows > 3.0 && (0.6..1.05).contains(&own) && most < 0.02);
}

/// The caravan loaded at its back snakes at 100 km/h, each swing wider than the last. Pads on the ball take the same off every swing, so the
/// gust's dies in three; on a greased ball they still win, slowly. A snaking caravan rolls on its ball as fast as it yaws, and the pads' torque is one for both
/// (`docs/decisions.md` §1571). The car's brakes, and the caravan's own, turn its growing into falling.
#[test]
fn what_stops_a_caravan_that_snakes() {
    let run = |aid: Aid| {
        let mut c =
            Cars::new(Kind::Sedan, Test::Tow { speed: 100.0 / 3.6, towed: Towed::Tail, aid, latch: Latch::Shut })
                .unwrap();
        let mut wide = Vec::new();
        for _ in 0..15 * RATE {
            c.step();
            let p = c.reading().pulled.unwrap();
            if p.wide > 0.0 && wide.last().is_none_or(|w: &f64| *w != p.wide.to_degrees()) {
                wide.push(p.wide.to_degrees());
            }
            if c.reading().over {
                break;
            }
        }
        println!("{aid:?}: {wide:.2?} degrees, {:.0} km/h at the end", c.reading().speed * 3.6);
        (wide[0], *wide.last().unwrap(), wide.iter().copied().fold(0.0, f64::max))
    };
    let jobs = [Aid::None, Aid::Pads, Aid::Greased, Aid::Car, Aid::Own].map(|a| std::thread::spawn(move || run(a)));
    let [none, pads, greased, car, own] = jobs.map(|j| j.join().unwrap());
    assert!(none.1 > 3.0 * none.0);
    assert!(pads.2 < 0.55 * none.0 && pads.1 < 0.35 * pads.0, "{pads:?}");
    assert!(greased.1 < 0.6 * greased.0 && greased.0 > 1.5 * pads.0, "{greased:?}");
    assert!(car.1 < 0.6 * car.2 && car.2 < 0.6 * none.2, "{car:?}");
    assert!(own.1 < 0.5 * own.2 && own.2 < 0.4 * none.2, "{own:?}");
}

/// Set down on its ball and never latched, a trailer comes along until a street's hump lifts its nose off, and one loaded behind is off at once. That
/// one's cable pulls its hand brake, a quarter of its weight (UN R13 has it hold on an 18 % slope), and it stands by itself; with no cable it rolls on into the car
/// that has stopped ahead. A nose that lands on the road is pushed back into its drawbar, which works the brakes without any cable.
#[test]
fn a_trailer_never_latched_jumps_off_its_ball() {
    let run = |towed: Towed, latch: Latch| {
        let speed = 50.0 / 3.6;
        let mut c = Cars::new(Kind::Sedan, Test::Tow { speed, towed, aid: Aid::None, latch }).unwrap();
        let place = |c: &Cars| c.car.world.pose(c.car.towed.as_ref().unwrap().body).unwrap().position;
        let (mut off, mut closest, mut slowed) = (None, f64::INFINITY, Vec::new());
        for _ in 0..40 * RATE {
            c.step();
            let r = *c.reading();
            if let Some(a) = r.pulled.unwrap().adrift {
                off.get_or_insert((r.time, place(&c)));
                if r.time > 3.0 {
                    closest = closest.min(a.gap);
                }
                if (1.0..3.0).contains(&r.time) {
                    slowed.push(a.speed);
                }
            }
            if r.over {
                break;
            }
        }
        let gone = off.map(|(t, at): (f64, DVec3)| (t, at.distance(place(&c))));
        let slows = slowed.first().zip(slowed.last()).map_or(0.0, |(a, b)| 0.5 * (a - b));
        println!("{towed:?} {latch:?}: off and went {gone:.1?} m, slowing at {slows:.2} m/s2, {closest:.1} m from it");
        (gone, slows, closest)
    };
    let jobs = [
        (Towed::Trailer, Latch::Shut),
        (Towed::Trailer, Latch::Bare),
        (Towed::Tail, Latch::Open),
        (Towed::Tail, Latch::Bare),
    ];
    let jobs = jobs.map(|(towed, latch)| std::thread::spawn(move || run(towed, latch)));
    let [shut, nose, open, bare] = jobs.map(|j| j.join().unwrap());
    assert!(shut.0.is_none() && nose.0.is_some_and(|(t, d)| t > 0.5 && d < 40.0));
    let hand = open.1 - bare.1;
    assert!((0.2..0.3).contains(&(hand / 9.806_65)), "its hand brake slows it by {hand} m/s2");
    assert!(open.2 > 10.0 && bare.2 < 1.0, "{open:?} {bare:?}");
}
