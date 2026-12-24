//! An articulated truck: 40 t on five axles.

use super::super::semi::{AXLES, BARREL, BEHIND, GRAVITY, MASS, MILK, SHELL, STANDS};
use super::super::{Axle, Hoses};
use super::*;

/// VH-03's band for a loaded 40 t truck, 58 to 68 m from 100 km/h on dry asphalt, straight.
#[test]
fn it_stops_from_a_hundred_in_its_band() {
    let r = ran(Kind::Artic, Test::Brake { wet: false, worn: false, abs: true });
    let p = r.pulled.unwrap();
    println!("{:.1} m, {:.4} m off its line, bent {:.4} rad", r.distance, r.off, p.angle);
    assert!((57.5..68.0).contains(&r.distance) && r.off.abs() < 0.05 && p.angle.abs() < 0.005, "{r:?}");
}

/// Council Directive 96/53/EC, annex I, 1.5: it turns within a circle of 12.5 m and one of 5.3 m, its outermost corner on the one and no side of
/// it inside the other. By hand its three axles follow one at the middle of them, which goes round `√(R² − L²)` from the centre where
/// the kingpin goes round `R`: 5.4 m to its inner side.
#[test]
fn it_turns_in_the_circle_the_law_gives_it() {
    let r = ran(Kind::Artic, Test::Turn);
    let [outer, inner] = r.swept.unwrap();
    println!("{outer:.2} m outside, {inner:.2} m inside, bent {:.3} rad", r.pulled.unwrap().angle);
    assert!((12.3..12.6).contains(&outer) && (5.3..5.9).contains(&inner), "{outer} m, {inner} m");
    // Its steered wheels are not driven, so each rolls free on a path of its own, the outer's a quarter longer.
    println!("slips {:.3?} at {:.1} m/s", r.slips, r.speed);
    assert!(r.speed > 1.0 && r.slips[..2].iter().all(|s| s.abs() < 0.03), "{:?}", r.slips);
}

/// Parked on 20° it stays where it stands (VH-05: 40 t truck).
#[test]
fn it_stands_on_a_steep_hill() {
    let mut c = Cars::new(Kind::Artic, Test::Park).unwrap();
    let steps = (c.stands_after() + 15.0) * f64::from(RATE);
    let mut n = 0.0;
    while n < steps {
        c.step();
        n += 1.0;
    }
    let r = c.reading();
    println!("crept {:.4} mm", r.distance * 1e3);
    assert!(r.distance < 1e-4, "{r:?}");
}

#[test]
fn it_takes_its_lane_change_without_a_cone() {
    let r = ran(Kind::Artic, Test::LaneChange(Kind::Artic.lane_speed()));
    println!("{:.2} g, {} cones, {:.2} m off", r.most, r.cones, r.off);
    assert!(r.cones == 0 && r.off.abs() < 0.1, "{r:?}");
}

/// How fast a bend at the kingpin grows, 1/s, by hand at `u`: two flat bodies pinned there, each axle's side force its stiffness times its slip
/// angle, a locked one's its friction times that: `stiff` holds the front's, the rear's and the trailer's, N/rad.
fn grows(stiff: [f64; 3], u: f64) -> f64 {
    let d = Kind::Artic.design();
    let (a, b) = ((1.0 - d.front) * d.wheelbase, d.front * d.wheelbase);
    let (turns, h) = (d.mass * a * b, b - 0.6);
    let (yaw, back) = (MASS * (13.57 * 13.57 + 2.5 * 2.5) / 12.0, AXLES[1] - BEHIND);
    let slope = |s: [f64; 5]| {
        let [p1, v1, r1, p2, r2] = s;
        let v2 = v1 - h * r1 - BEHIND * r2;
        let front = stiff[0] * (p1 - (v1 + a * r1) / u);
        let rear = stiff[1] * (p1 - (v1 - b * r1) / u);
        let held = stiff[2] * (p2 - (v2 - back * r2) / u);
        let (push, turn) = (front + rear, a * front - b * rear);
        let give = 1.0 / d.mass + h * h / turns + 1.0 / MASS + BEHIND * BEHIND / yaw;
        // The pin's side force that keeps the two together there.
        let pin = (held / MASS - BEHIND * back * held / yaw - push / d.mass + h * turn / turns) / give;
        [r1, (push + pin) / d.mass, (turn - h * pin) / turns, r2, (-back * held - BEHIND * pin) / yaw]
    };
    let mut s = [1e-6, 0.0, 0.0, 0.0, 0.0];
    let (dt, mut last) = (1e-3, 0.0);
    let bent = |s: &[f64; 5]| s[3] - s[0];
    for n in 0..4_000 {
        let k = slope(s);
        let mid = slope(core::array::from_fn(|i| s[i] + 0.5 * dt * k[i]));
        s = core::array::from_fn(|i| s[i] + dt * mid[i]);
        if n == 2_999 {
            last = bent(&s);
        }
    }
    libm::log((bent(&s) / last).abs())
}

/// Stopped hard on a wet bend, it goes the way of the axle that locks: with its anti-lock all
/// working it keeps the bend; its front axle locked, it leaves the bend straight on; its drive axle locked, the trailer pushes it round and it
/// folds, as fast as by hand; and its trailer's locked, the trailer swings out behind it, slowly.
#[test]
fn it_goes_the_way_of_the_axle_that_locks() {
    let jobs = [None, Some(Axle::Steer), Some(Axle::Drive), Some(Axle::Trailer)].map(|axle| {
        std::thread::spawn(move || {
            let mut c = Cars::new(Kind::Artic, Test::Fold(axle)).unwrap();
            let mut bent = Vec::new();
            loop {
                c.step();
                let r = c.reading();
                bent.push((r.time, r.speed, r.pulled.unwrap().angle));
                if r.over {
                    let [front, rear] = c.car.learnt().stiff;
                    let size = c.car.semi.as_ref().unwrap().tyres().next().unwrap().size();
                    let load = kn_units::Newtons::new(MASS * 9.806_65 * BEHIND / AXLES[1] / 6.0);
                    let gauge = kn_units::Pascals::new(size.placard.value());
                    let stiff = [front, rear, 6.0 * size.load.cornering_stiffness(load, gauge).value()];
                    return (bent, *r, stiff);
                }
            }
        })
    });
    let [(held, kept, stiff), (_, plain, _), (folds, folded, _), (swings, swung, _)] = jobs.map(|j| j.join().unwrap());
    let at = |b: &[(f64, f64, f64)], angle: f64| b.iter().find(|x| x.2.abs() > angle).copied();
    println!("kept {kept:?}\nplain {plain:?}\nfolded {folded:?}\nswung {swung:?}");
    // Left, the bend's way, is less than nothing in `off`.
    assert!(held.iter().all(|x| x.2.abs() < 0.03) && kept.off < -2.5, "all working: {kept:?}");
    assert!(plain.off > kept.off + 0.8 && plain.pulled.unwrap().angle.abs() < 0.03, "its front locked: {plain:?}");
    // The tractor turns into the bend, away from its trailer: the trailer's nose is to the right of its tail.
    let (from, to) = (at(&folds, 0.05).unwrap(), at(&folds, 0.2).unwrap());
    let rate = libm::log(to.2 / from.2) / (to.0 - from.0);
    let wet = 0.5 * 9.806_65;
    let hand = grows([stiff[0], wet * 10_700.0, stiff[2]], 0.5 * (from.1 + to.1));
    println!("{stiff:.0?}");
    println!("folds at {rate:.2} a second, by hand {hand:.2}");
    assert!(to.2 < 0.0 && folded.speed > 5.0 && (rate / hand - 1.0).abs() < 0.5, "{rate} {hand}");
    let (from, to) = (at(&swings, 0.05).unwrap(), swings.last().unwrap());
    println!("swings {:.2} rad in {:.2} s", to.2, to.0 - from.0);
    assert!(to.2 > 0.2 && to.0 - from.0 > 1.0 && swung.speed < 0.1, "{swung:?}");
}

/// Round the 50 m circle ever faster, it neither slides nor turns over but lifts its inner wheels, the one that drives among them, and so goes no
/// faster: at what tips its trailer by statics, half its track less what its load leans out, over its load's height.
#[test]
fn it_lifts_its_inner_wheels_before_it_slides() {
    let r = ran(Kind::Artic, Test::Skidpad);
    let [inner, outer] = r.pulled.unwrap().loads;
    let tips = (0.5 * 2.05 - 2.0 * r.roll.abs()) / 2.0;
    println!("{:.3} g, {tips:.3} by hand; {inner:.0} N inside, {outer:.0} outside", r.lateral);
    assert!((r.lateral / tips - 1.0).abs() < 0.12 && inner < 0.05 * outer, "{r:?}");
}

/// Half full of milk it lifts its inner wheels sooner than the same milk made fast would let it, though that stands lower than the box's load.
/// A round barrel's liquid presses through its axis, so it tips as if it all lay there.
#[test]
fn half_full_it_lifts_them_sooner() {
    let r = ran(Kind::Tanker, Test::Skidpad);
    let p = r.pulled.unwrap();
    let [inner, outer] = p.loads;
    let axles = 6.0 * Kind::Truck.design().corner.iter().sum::<f64>();
    let [milk, _] = MILK;
    let tips = |over: f64| {
        let high = ((MASS - milk - axles) * SHELL + axles * 0.5 + milk * over) / MASS;
        (0.5 * 2.05 - high * r.roll.abs()) / high
    };
    let (free, fast) = (tips(STANDS[1]), tips(STANDS[1] - 2.0 * BARREL[1] / (3.0 * core::f64::consts::PI)));
    println!(
        "{:.3} g, {free:.3} by hand, {fast:.3} made fast; {inner:.0} N inside, {outer:.0} outside, {p:?}",
        r.lateral
    );
    assert!((r.lateral / free - 1.0).abs() < 0.12 && r.lateral < 0.95 * fast && inner < 0.05 * outer, "{r:?}");
}

/// Its milk runs forward as it stops from 100 km/h, and back and forth long after, each way once in the time a wave takes along a trough
/// as deep as the milk is on the mean: `ω² = π g / L · tanh(π h / L)`.
#[test]
fn its_milk_goes_on_after_it_has_stopped() {
    let mut c = Cars::new(Kind::Tanker, Test::Brake { wet: false, worn: false, abs: true }).unwrap();
    let (mut most, mut stood, mut turns) = ([0.0_f64; 2], None, Vec::new());
    let mut was = 0.0;
    while turns.len() < 5 {
        c.step();
        let r = *c.reading();
        let s = r.pulled.unwrap().surge.unwrap();
        most = [most[0].max(s.push[0]), most[1].max(s.gone[0])];
        if r.over {
            stood = stood.or(Some(r));
            if was * s.gone[0] < 0.0 {
                turns.push(r.time);
            }
        }
        was = s.gone[0];
        assert!(r.time < 90.0, "{r:?}");
    }
    let r = stood.unwrap();
    let [l, d] = BARREL;
    let (k, deep) = (core::f64::consts::PI / l, 0.125 * core::f64::consts::PI * d);
    let hand = core::f64::consts::PI / (k * GRAVITY * libm::tanh(k * deep)).sqrt();
    let each = (turns[4] - turns[0]) / 4.0;
    println!("{:.1} m; {most:.1?} N and m at most; {each:.2} s each way, {hand:.2} by hand; {turns:.2?}", r.distance);
    let weighs = MILK[0] * GRAVITY;
    assert!((55.0..68.0).contains(&r.distance) && r.off.abs() < 0.05, "{r:?}");
    assert!(most[0] > 0.5 * weighs && most[0] < 2.0 * weighs && most[1] < 0.25 * l, "{most:?}");
    assert!((each / hand - 1.0).abs() < 0.05);
}

/// Regulation 13, §5.2.2: with its red line torn the trailer brakes by itself, with 13.5 % of its weight at the least, and its driver has
/// touched nothing; with the yellow one torn the pedal still has all its brakes, by letting the red one's air out, a little later.
#[test]
fn it_stops_with_a_line_torn() {
    let [whole, supply, control] = [Hoses::Whole, Hoses::Supply, Hoses::Control]
        .map(|torn| std::thread::spawn(move || ran(Kind::Artic, Test::Lines(torn))))
        .map(|run| run.join().unwrap());
    for r in [whole, supply, control] {
        println!("{:.1} m in {:.2} s, {:?}", r.distance, r.time, r.pulled.unwrap().air);
        assert!(r.off.abs() < 0.3 && r.pulled.unwrap().angle.abs() < 0.03, "{r:?}");
    }
    let slowed = 0.5 * (80.0_f64 / 3.6).powi(2) / supply.distance * 40_000.0 / (MASS * GRAVITY);
    println!("{slowed:.3} of the trailer's weight");
    assert!(slowed > 0.135 && supply.pulled.unwrap().air.unwrap().alone);
    assert!(control.distance > whole.distance && control.distance < 1.25 * whole.distance);
}
