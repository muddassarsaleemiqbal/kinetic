//! The four stations against hand figures: Klingel's wavelength, the films' friction, Nadal's limit and the parted
//! bogies.

mod shunt;

use super::{
    Angle, Burning, Climb, Diamond, Driver, Ends, Leaves, Load, Ride, Riding, Road, Rode, Season, Siding, Sleepers,
    Sunny, Sway, Tread, Turnout,
};
use crate::traction::train::profile::RADIUS;
use kn_rail::buckle::{Ballast, Track, gape};
use kn_rail::creep::Railhead;
use kn_rail::hotbox::State;
use kn_rail::level::Lights;
use kn_units::{DeltaKelvin, NewtonsPerMeter};

/// The physics steps a second.
const RATE: u32 = 240;

#[test]
fn a_wheelset_sways_at_klingels_wavelength() {
    // 2π √(0.46 × 0.75 / 0.025) = 23.34 m on the new 1:40 tread, and 11.67 m on the worn 1:10.
    for (tread, hand) in [(Tread::New, 23.34), (Tread::Hollow, 11.67)] {
        let mut s = Sway::new(5.0, tread).unwrap();
        while s.reading().wave.is_none() {
            assert!(!s.step());
        }
        let wave = s.reading().wave.unwrap();
        println!("{tread:?}: {wave:.2} m against {hand} m");
        assert!((wave / hand - 1.0).abs() < 0.03, "{wave} against {hand}");
    }
}

/// Its axle stands 0.46 + 0.028 − 0.172 = 0.316 m high on the sleepers, a flange's tip and a rail's height lower than on the rails. A second after it is thrown off, it cuts into
/// their edges as it strikes them and hops from one to another. Where in its hop it is at a time hangs on where it left the rails, so sixteen of them are watched, at speeds an
/// eighth of a metre a second apart: half of them come down to within a centimetre of there, and half never hop to their height on the rails (`docs/decisions.md` §1544). One in fifty
/// or so strikes from flange to flange without climbing, until that has stopped it.
#[test]
fn a_worn_wheelset_derails_at_speed_and_runs_on_the_bed() {
    let runs = std::array::from_fn::<_, 16, _>(|k| {
        std::thread::spawn(move || {
            let mut s = Sway::new(39.0 + 0.125 * f64::from(u8::try_from(k).unwrap()), Tread::Hollow).unwrap();
            let mut left = 0;
            let (mut low, mut high) = (f64::MAX, 0.0_f64);
            while left < 2 * RATE {
                assert!(!s.step());
                if left == 0 && s.reading().speed < 20.0 {
                    return None;
                }
                left += u32::from(s.reading().derailed);
                if left > RATE {
                    (low, high) = (low.min(s.front().y), high.max(s.front().y));
                }
            }
            Some([low, high, s.reading().speed])
        })
    });
    let runs = runs.map(|r| r.join().unwrap());
    let thrown: Vec<[f64; 3]> = runs.into_iter().flatten().collect();
    let middle = |i: usize| {
        let mut all: Vec<f64> = thrown.iter().map(|r| r[i]).collect();
        all.sort_by(f64::total_cmp);
        0.5 * (all[(all.len() - 1) / 2] + all[all.len() / 2])
    };
    let [low, high, speed] = [0, 1, 2].map(middle);
    println!("on the sleepers at {low:.3} to {high:.3} m, down to {speed:.1} m/s; {runs:.3?}");
    assert!(thrown.len() >= 14, "{runs:?}");
    assert!((low - 0.316).abs() < 0.01 && high < RADIUS, "{low} to {high}");
    assert!(thrown.iter().all(|[_, _, v]| (25.0..38.5).contains(v)), "{runs:?}");
}

#[test]
fn a_wheelset_climbs_a_little_past_nadal() {
    for greased in [false, true] {
        let mut s = Climb::new().unwrap();
        if greased {
            s.grease();
        }
        let (mut worst, mut k) = (0.0_f64, 0);
        while !s.reading().derailed {
            s.step();
            k += 1;
            // Harder by 20 kN every half second, once it runs steadily in the curve.
            if k > 12 * RATE && k % (RATE / 2) == 0 {
                s.set_push(true);
            }
            if k > 12 * RATE {
                worst = worst.max(s.reading().mean);
            }
            assert!(k < 40 * RATE, "never climbed: {:?}", s.reading());
        }
        let nadal = s.reading().nadal;
        println!("greased {greased}: climbed at {worst:.3} against {nadal:.3}, pushed {:.0} N", s.reading().push);
        assert!((1.0..1.25).contains(&(worst / nadal)), "{worst} against {nadal}");
    }
}

#[test]
fn thrown_under_the_wagon_the_blades_part_its_bogies() {
    let mut s = Turnout::new(true).unwrap();
    while !s.step() {}
    assert_eq!((s.reading().routes, s.reading().derailed), ([0, 4], 0));

    let mut s = Turnout::new(false).unwrap();
    while s.reading().routes[0] < 2 {
        assert!(!s.step());
    }
    s.throw();
    while !s.reading().split() {
        assert!(!s.step());
    }
    while !s.step() {}
    println!("{:?}", s.reading());
    assert_eq!((s.reading().routes, s.reading().derailed), ([2, 2], 4));
}

#[test]
fn leaves_spin_the_wheels_and_sand_bites() {
    // The locomotive alone: its wheels are asked for the same as with its wagons.
    let mut s = Leaves::with(0).unwrap();
    // Its six wheelsets lie over 17 m; the leaves begin at 250 m.
    while s.reading().along < 270.0 {
        assert!(!s.step());
    }
    let spinning = s.reading();
    // The driver sands, shuts off until the wheels bite, and asks for 80 kN, 0.06 of the weight.
    s.sanding = true;
    (0..5).for_each(|_| s.set_notch(false));
    while s.reading().slip > 0.3 {
        assert!(!s.step());
    }
    (0..2).for_each(|_| s.set_notch(true));
    for _ in 0..RATE {
        assert!(!s.step());
    }
    let sanded = s.reading();
    println!("{spinning:?}\n{sanded:?}");
    // The film gives no more than its friction, 0.05 of the weight. The sand, over a quarter of it, holds more.
    assert!(sanded.along < 800.0, "past the leaves");
    assert_eq!((spinning.head, sanded.head), (Railhead::Leaves, Railhead::Sanded));
    assert!(spinning.adhesion < 0.05 && spinning.slip > 5.0);
    assert!((sanded.adhesion / 0.0604 - 1.0).abs() < 0.1 && sanded.slip < 0.5, "{}", sanded.adhesion);
}

/// Under the storm the line is wet from end to end and a day's leaves cover 1 − e^−3 = 95 % of the wood's stretch, give or
/// take where the fall is in the year. The black film lets go of the wheels as on a dry day, whatever the rain.
#[test]
fn a_storm_wets_the_line_and_its_leaves_let_go() {
    let mut s = Leaves::with(0).unwrap();
    assert!(s.rain());
    let before = s.reading();
    assert!(before.film.water > 0.9 && before.film.leaves == 0.0, "{before:?}");
    while s.reading().along < 270.0 {
        assert!(!s.step());
    }
    let r = s.reading();
    println!("{before:?}\n{r:?}");
    assert_eq!(r.head, Railhead::Leaves);
    assert!((0.85..0.96).contains(&r.film.leaves) && r.adhesion < 0.07 && r.slip > 3.0, "{r:?}");
}

/// The curve leads the wagon's outer flanges along the very rail the frog breaks. Its check rails hold the inner wheels
/// by their backs and it runs through on either route; taken up, the first wheel over the gap picks the nose.
#[test]
fn the_check_rails_lead_the_wagon_past_the_frogs_nose() {
    for (diverging, checked) in [(true, true), (false, true), (true, false)] {
        let mut s = Turnout::new(diverging).unwrap();
        if !checked {
            s.lift_checks();
        }
        while !s.step() {}
        let r = s.reading();
        println!("diverging {diverging}, checked {checked}: {r:?}");
        assert_eq!(r.checked, checked);
        if checked {
            assert!(r.picked == 0 && r.derailed == 0, "{r:?}");
        } else {
            assert!(r.picked > 0 && r.derailed >= r.picked, "{r:?}");
        }
    }
}

/// An S1002 was drawn from worn wheels, to keep its shape as it wears. Rolled at 47 km/h, too fast for a lone wheelset, it
/// sways out to its flange's root and wears there most; near half a millimetre gone, it steers no harder than it did, by a
/// third less, where a cone goes hollow and steers harder. Turned on the lathe by its hollow it has its own profile again, smaller.
#[test]
fn an_s1002_keeps_its_conicity_as_it_wears_and_the_lathe_gives_it_back() {
    let mut s = Sway::new(13.0, Tread::Wearing).unwrap();
    let new = s.reading();
    assert!((0.10..0.18).contains(&new.conicity) && new.wear.is_some_and(|w| w.hollow == 0.0), "{new:?}");
    (0..16 * RATE).for_each(|_| assert!(!s.step()));
    let r = s.reading();
    let worn = r.wear.unwrap();
    println!("{new:?}\n{r:?}");
    assert!(worn.hollow > 3e-4 && worn.hollow < 3e-3 && worn.turned == 0.0 && !r.derailed, "{r:?}");
    assert!((0.55..1.1).contains(&(r.conicity / new.conicity)) && r.swing > 0.005, "{r:?}");
    assert!(s.turn());
    let turned = s.reading();
    let cut = turned.wear.unwrap();
    assert!(cut.hollow == 0.0 && cut.turned >= worn.hollow, "{turned:?}");
    assert!((turned.conicity / new.conicity - 1.0).abs() < 0.01, "{turned:?}");
    (0..RATE).for_each(|_| assert!(!s.step()));
    assert!(!s.reading().derailed);
    assert!(!Sway::new(10.0, Tread::New).unwrap().turn(), "a cone is not turned here");
}

/// Rides `setting` for `seconds` and reads the last two.
fn ridden(setting: Riding, seconds: u32) -> Rode {
    let mut s = Ride::new(setting).unwrap();
    (0..seconds * RATE).for_each(|_| assert!(!s.step()));
    println!("{setting:?}: {:?}", s.reading());
    s.reading()
}

/// Shoved aside on true track, a wagon on Y25 bogies runs steady again below its critical speed and hunts from flange to
/// flange above it. Dusza's model of one, whose springs these are and whose dampers are viscous, puts it at 134 km/h empty and
/// 111 full; Europe runs them at 100 to 120.
#[test]
fn an_empty_wagon_hunts_past_its_critical_speed() {
    let at = |kmh: f64, load: Load| Riding { speed: kmh / 3.6, load, class: None };
    let steady = [ridden(at(110.0, Load::Empty), 6), ridden(at(110.0, Load::Full), 6)];
    let hunting = ridden(at(150.0, Load::Empty), 6);
    for r in steady {
        assert!(r.sway < 1e-3 && r.shakes[1] < 0.1 && r.lightest > 0.85, "{r:?}");
    }
    assert!(hunting.sway > 4e-3 && hunting.shakes[1] > 0.5 && hunting.derailed == 0, "{hunting:?}");
    // 19 kN a box on its outer coils alone, and 104 kN on both.
    let pressed = steady.map(|r| 0.5 * (r.pressed[0] + r.pressed[1]) * 1e3);
    assert!((pressed[0] - 18.8).abs() < 1.0 && (pressed[1] - 61.0).abs() < 2.0, "{pressed:?}");
}

/// A coach's bogies hunt at 200 km/h and more unless oil between them and the body holds them from yawing: Dusza's coach,
/// whose springs and dampers these are, at 222 km/h without and past 388 with. Ours hunts from about 240 without. With them
/// it runs steady at 300.
#[test]
fn a_coachs_yaw_dampers_hold_it_past_the_speed_it_hunts_at() {
    let at = |kmh: f64, load: Load| Riding { speed: kmh / 3.6, load, class: None };
    let steady = [ridden(at(200.0, Load::Coach), 8), ridden(at(300.0, Load::Damped), 8)];
    let hunting = ridden(at(260.0, Load::Coach), 8);
    for r in steady {
        assert!(r.sway < 1e-3 && r.shakes[1] < 0.1 && r.lightest > 0.85, "{r:?}");
    }
    assert!(hunting.sway > 4e-3 && hunting.derailed == 0, "{hunting:?}");
}

/// At 80 km/h FRA's class 2, good for 40, shakes an empty wagon harder than class 6 does, and its springs keep it on.
#[test]
fn rough_track_shakes_a_wagon_by_its_class() {
    let at = |class: u8| ridden(Riding { speed: 80.0 / 3.6, load: Load::Empty, class: Some(class) }, 5);
    let (good, poor) = (at(6), at(2));
    assert!(poor.shakes[0] > 1.5 * good.shakes[0] && good.shakes[0] > 0.05, "{poor:?} {good:?}");
    assert!(good.derailed == 0 && poor.derailed == 0);
    assert!(poor.pressed[1] - poor.pressed[0] > good.pressed[1] - good.pressed[0]);
}

/// Eighty get on a coach that rides on air: it goes down some 30 mm, its valves bring it back up within a station stop, and its
/// springs' pressure has gone up by the people's weight on their area.
#[test]
fn a_coach_on_air_is_brought_back_level_as_it_fills() {
    let mut s = Ride::new(Riding { speed: 40.0 / 3.6, load: Load::Air, class: None }).unwrap();
    // Before its first step it reads as it was built: every wheel at its load, the springs under theirs.
    let r = s.reading();
    assert!(r.lightest == 1.0 && r.pressed.iter().all(|p| p.is_finite()) && r.pressed[0] <= r.pressed[1], "{r:?}");
    let level = |s: &Ride| s.reading().air.unwrap().0.map(|a| a[1]);
    let bars = |s: &Ride| s.reading().air.unwrap().0.map(|a| a[0] / 1e5);
    let run = |s: &mut Ride, seconds: usize| {
        (0..240 * seconds)
            .map(|_| {
                assert!(!s.step());
                level(s)[0]
            })
            .fold(f64::INFINITY, f64::min)
    };
    // Out of the lean the gust at its start left it in.
    run(&mut s, 30);
    let empty = (level(&s), bars(&s));
    assert!(s.board(80));
    let least = run(&mut s, 45);
    let full = (level(&s), bars(&s));
    println!("empty {empty:?}, down to {least:.3}, full {full:?}: {:?}", s.reading());
    for k in 0..4 {
        assert!((empty.0[k] - 0.2).abs() < 0.0065 && (full.0[k] - 0.2).abs() < 0.007, "{empty:?} {full:?}");
        let more = 80.0 * 80.0 * 9.806_65 / 4.0 / 0.13 / 1e5;
        assert!((full.1[k] - empty.1[k] - more).abs() < 0.12, "{empty:?} {full:?}, {more} bar more by hand");
    }
    assert!(least < 0.185 && s.reading().derailed == 0);
}

/// One of its springs splits at 100 km/h: the check between them lets the one beside it down too but for 1.5 bar, the coach comes
/// down on its rubber at that end, leans little, and stays on the rails.
#[test]
fn a_coach_whose_air_spring_splits_comes_down_level_and_stays_on() {
    let mut s = Ride::new(Riding { speed: 100.0 / 3.6, load: Load::Air, class: Some(4) }).unwrap();
    for _ in 0..240 * 4 {
        assert!(!s.step());
    }
    let steady = s.reading();
    s.split(0);
    for _ in 0..240 * 20 {
        assert!(!s.step());
    }
    let r = s.reading();
    println!("steady {steady:?}\nsplit {r:?}");
    let air = r.air.unwrap().0;
    assert!(air[0][0] < 0.3e5 && air[1][0] < 1.8e5, "{air:?}");
    assert!((air[0][1] - air[1][1]).abs() < 0.02 && air[0][1] < 0.178, "{air:?}");
    assert!(r.derailed == 0 && r.shakes[0] < 2.0 * steady.shakes[0], "{steady:?} {r:?}");
}

/// Its air is saved with it: a coach read back from its saved air goes on as the one that was saved.
#[test]
fn a_coachs_air_is_saved_with_it() {
    let mut s = Ride::new(Riding { speed: 40.0 / 3.6, load: Load::Air, class: Some(5) }).unwrap();
    s.board(40);
    for _ in 0..240 {
        s.step();
    }
    let bytes = s.air_saved().unwrap();
    let other = kn_save::from_bytes::<crate::traction::air::Air>(&bytes).unwrap();
    let shown =
        |a: &crate::traction::air::Air| a.bags(s.world()).map(|(p, h)| [p.value(), h.value()]).collect::<Vec<_>>();
    assert_eq!(shown(&other), s.reading().air.unwrap().0.to_vec());
    assert_eq!(kn_save::to_bytes(&other).unwrap(), bytes);
}

/// Its traction rods brake a coach's body by its bogies, low down: each holds half the body's weight times how hard it slows, less what the
/// springs' shear takes, and the body goes 3 mm on them where on its springs alone it would go 50. By statics each axle's load changes by
/// what the body's own moment about the rods puts on its bogie, and what its bogie's about the rails puts on its axles.
#[test]
fn a_coachs_rods_brake_it_low_down() {
    let mut coach = Ride::new(Riding { speed: 60.0 / 3.6, load: Load::Damped, class: None }).unwrap();
    let run = |coach: &mut Ride, steps: usize| {
        let (mut loads, mut gone, mut held) = ([0.0; 4], 0.0, 0.0);
        for n in 0..steps {
            coach.step();
            if n + 240 >= steps {
                let (now, far) = coach.stands();
                loads.iter_mut().zip(now).for_each(|(sum, l)| *sum += l / 240.0);
                gone += far / 240.0;
                held += coach.rods().iter().sum::<f64>() / 240.0;
            }
        }
        (loads, gone, held)
    };
    let (still, ..) = run(&mut coach, 2_400);
    let from = coach.reading().speed;
    coach.brake();
    let (loads, gone, held) = run(&mut coach, 1_440);
    let slows = (from - coach.reading().speed) / 6.0;
    let changes: Vec<f64> = loads.iter().zip(still).map(|(l, s)| (l - s) / 1e3).collect();
    // The body: 32 t, its centre at 1.8 m, on bogies 9.5 m either side of it; a bogie: its frame of 2.6 t and its wheelsets and boxes of 2 t.
    let (rod, lift) = (0.6, 0.46);
    // Its two wheelsets of 1.8 t stop turning too, half a disc's worth each.
    let bogie = 16.0 * rod + 2.6 * (lift + 0.3) + 2.0 * 2.0 * lift + 2.0 * 0.5 * 1.8 * lift;
    let (within, between) = (slows * bogie / 2.5, slows * 32.0 * (1.8 - rod) / 19.0 / 2.0);
    let hand = [between + within, between - within, within - between, -within - between];
    println!(
        "slows at {slows:.3}, {changes:.2?} kN, by hand {hand:.2?}; gone {:.2} mm, rods hold {held:.0} N",
        gone * 1e3
    );
    assert!(changes.iter().zip(hand).all(|(c, h)| (c - h).abs() < 0.08 * within), "{changes:?} {hand:?}");
    assert!((held.abs() / (32e3 * slows) - 0.94).abs() < 0.04 && (2e-3..5e-3).contains(&gone.abs()), "{held} {gone}");
}

/// A full wagon's flanges push the rails of a 150 m curve apart with some 60 kN each: its wheels' friction turns it against the curve, two wheels'
/// worth, `2 μ Q`. Old timber that gives at 70 kN holds it for good; where the spikes give at 58 the rails go a few millimetres the first time
/// and a wheel drops between them the second; and rotten timber lets it down at once.
#[test]
fn rotten_sleepers_let_the_rails_spread_until_a_wheel_drops() {
    let runs = [Sleepers::Aged, Sleepers::Loose, Sleepers::Rotten].map(|sleepers| {
        std::thread::spawn(move || {
            let mut s = Siding::new(sleepers).unwrap();
            let (mut first, mut push) = (0.0, Vec::new());
            loop {
                let over = s.step();
                let r = s.reading();
                // A flange that presses, not one that strikes or only rubs.
                if r.derailed == 0 && r.push > 30e3 {
                    push.push(r.push);
                }
                first = if r.passes == 0 { r.wide } else { first };
                if over || r.passes > 2 {
                    push.sort_by(f64::total_cmp);
                    return (r, first, push[push.len() / 2]);
                }
            }
        })
    });
    let [(holds, _, push), (gives, first, _), (falls, _, _)] = runs.map(|r| r.join().unwrap());
    println!("{:.0} kN; {holds:?}\n{first:.4} m, then {gives:?}\n{falls:?}", push / 1e3);
    let hand = 2.0 * 0.3 * 90e3 * 9.806_65 / 8.0;
    assert!((push / hand - 1.0).abs() < 0.25, "{push} N, {hand} by hand");
    assert!(holds.derailed == 0 && holds.wide < 1e-3, "{holds:?}");
    assert!((3e-3..15e-3).contains(&first) && gives.derailed > 0 && gives.passes == 1, "{first} {gives:?}");
    assert!(falls.derailed > 0 && falls.passes == 0 && falls.wide > 0.035, "{falls:?}");
}

/// A full wagon to and fro over welded track 25 mm out of line at its middle, on rails 32 K warmer than they were laid, a common summer's noon. On
/// settled ballast the track stays. Lately tamped, it goes further at every pass, as FRA's 34 lb/in curve at Pueblo did past 22 K and gave way at 34 K
/// after ten, until a wheel comes off. At 52 K it jumps. At 45 K colder a bad weld lets go and the wagon runs on over the gap.
#[test]
fn a_hot_track_kinks_under_a_wagon_and_a_cold_one_breaks() {
    let cases =
        [(Season::Summer, false, 3), (Season::Summer, true, 12), (Season::Heat, true, 4), (Season::Frost, false, 2)];
    let runs = cases.map(|(season, tamped, passes)| {
        std::thread::spawn(move || {
            let mut s = Sunny::new(season, tamped, Ends::Welded).unwrap();
            let mut gone = vec![0.0];
            loop {
                let over = s.step();
                let r = s.reading();
                if r.derailed == 0 && usize::try_from(r.passes) == Ok(gone.len()) {
                    gone.push(r.aside);
                }
                if over || r.passes == passes {
                    return (r, gone);
                }
            }
        })
    });
    let [(holds, _), (drags, gone), (jumps, _), (breaks, _)] = runs.map(|r| r.join().unwrap());
    println!("{holds:?}\n{drags:?} {gone:?}\n{jumps:?}\n{breaks:?}");
    assert!(holds.derailed == 0 && holds.aside < 0.01, "{holds:?}");
    assert!(gone.windows(2).all(|w| w[1] > w[0]) && gone.len() > 2, "{gone:?}");
    assert!(drags.derailed > 0 && drags.aside > 0.15 && drags.passes < 12, "{drags:?}");
    assert!(jumps.derailed > 0 && jumps.aside > 0.2 && jumps.push[0] < 0.5 * jumps.push[1], "{jumps:?}");
    // By hand each side draws back until its ballast holds it: N² / (E A r), the jerk of the break on top.
    let track = Track::concrete(Ballast::granite(NewtonsPerMeter::new(17.5e3)));
    let hand = gape(&track, DeltaKelvin::new(45.0)).value();
    println!("{hand}");
    assert!(breaks.derailed == 0 && (1.0..1.4).contains(&(breaks.gap / hand)), "{breaks:?}, {hand} by hand");
}

/// The same track of bolted 18 m rails on the same loose ballast. At a summer's noon its rails have grown into their gaps and it lies as it was laid, where the welded one was
/// dragged off its line; with no gaps left it goes as the welded one went. In the frost no rail breaks: the joints stand at the 13 mm their bolts let them, and the wheels
/// strike them harder than in the summer.
#[test]
fn a_bolted_track_lies_still_in_the_sun_until_its_gaps_are_shut() {
    let cases = [(Season::Summer, Ends::Bolted, 4), (Season::Summer, Ends::Shut, 4), (Season::Frost, Ends::Bolted, 2)];
    let runs = cases.map(|(season, ends, passes)| {
        std::thread::spawn(move || {
            let mut s = Sunny::new(season, true, ends).unwrap();
            loop {
                let over = s.step();
                let r = s.reading();
                if over || r.passes == passes {
                    return r;
                }
            }
        })
    });
    let [lies, goes, clatters] = runs.map(|r| r.join().unwrap());
    println!("{lies:?}\n{goes:?}\n{clatters:?}");
    assert!(lies.derailed == 0 && lies.aside < 0.01 && lies.push[0] < 0.3 * lies.push[1], "{lies:?}");
    assert!(lies.joint.unwrap() < 0.002, "{lies:?}");
    assert!(goes.derailed > 0 && goes.joint.unwrap() < 1e-3, "{goes:?}");
    assert!(clatters.derailed == 0 && clatters.gap == 0.0, "{clatters:?}");
    assert!((clatters.joint.unwrap() - 0.013).abs() < 1e-6 && clatters.blow > 1.1 * lies.blow, "{clatters:?}");
}

/// A full wagon's broken bearing seizes within a few kilometres of its hour's running, burns its journal off in minutes, and its axle, held at the other end alone, lifts out
/// of its rail and drags along on the sleepers. The frame's corner sinks: the springs on the diagonal beside it have the bogie's 414 kN between them, 207 each for 104 before, which presses each from 62 mm
/// onto its solid at 91, and the frame leans over them by 58 mm at the free corner, and by up to another 62 as the spring across from it lets go. One whose bearing is sound runs on, hardly warm.
#[test]
fn a_broken_bearing_burns_its_axle_off_and_derails_its_wagon() {
    let mut s = Burning::new(true).expect("the wagon builds");
    let (mut was, mut t, mut seized, mut burnt, mut off) = (State::Failing, 0.0, None, None, None);
    let (mut before, mut sunk) = (0.0, (f64::MAX, 0.0_f64));
    loop {
        let over = s.step();
        t += 1.0 / f64::from(RATE);
        let r = s.reading();
        if r.state != was {
            match r.state {
                State::Seized => seized = Some(t),
                State::Burnt => burnt = Some(t),
                _ => {}
            }
            was = r.state;
        }
        if r.derailed > 0 && off.is_none() {
            off = Some(t);
        }
        let (box_, _, gone) = s.journal().unwrap();
        if !gone {
            before = box_.position.y;
        } else if off.is_some_and(|off| t > off + 1.0) {
            sunk = (sunk.0.min(before - box_.position.y), sunk.1.max(before - box_.position.y));
        }
        if over {
            break;
        }
    }
    let r = s.reading();
    println!("seized {seized:?}, burnt {burnt:?}, off {off:?}, corner down by {sunk:.3?}; {r:?} {:.2?}", s.front());
    let (seized, burnt, off) = (seized.unwrap(), burnt.unwrap(), off.expect("derailed"));
    assert!((60.0..300.0).contains(&(4.0 * (burnt - seized))), "{}", 4.0 * (burnt - seized));
    assert!(off >= burnt && off - burnt < 5.0, "{off} {burnt}");
    assert!(sunk.0 > 0.058 && sunk.1 < 0.12, "{sunk:?}");
    assert!(r.speed < 13.0 && s.front().y > 0.5, "{r:?}");
    let mut s = Burning::new(false).unwrap();
    for _ in 0..480 {
        assert!(!s.step());
    }
    let r = s.reading();
    assert!(r.state == State::Sound && r.derailed == 0 && (10.0..30.0).contains(&r.warmer[0]), "{r:?}");
}

/// A clear July day on rails laid at 10 °C and tamped lately: the wagon runs over them all morning, and near
/// the warmest of the day, at 14 h, the track goes aside under it: on its third run or its fourth, by which wheel meets the flaw how (eight starts
/// each before and after decisions §1444: 12.3 h or 14.5 h).
#[test]
fn a_july_day_drags_the_track_aside_near_its_warmest() {
    let mut s = Sunny::new(Season::Day, true, Ends::Welded).unwrap();
    while !s.step() {}
    let r = s.reading();
    println!("{r:?}");
    let (hour, [_, rail]) = r.day.unwrap();
    assert!(r.derailed > 0 && (10.0..15.0).contains(&hour) && r.aside > 0.1 && rail > 310.0, "{r:?}");
}

/// Runs a crossing to its end; what it read as each thing happened.
fn crosses(driver: Driver) -> impl Fn(&str) -> Option<super::Crossed> {
    let mut s = Road::new(driver, 0.9).unwrap();
    let mut out: Vec<(&str, super::Crossed)> = Vec::new();
    loop {
        let over = s.step();
        let r = s.reading();
        let now = [
            ("amber", r.lights == Lights::Amber),
            ("red", r.lights == Lights::Red),
            ("down", r.booms.iter().all(|b| b.0 < 0.02)),
            ("train", r.train.1 <= 0.0),
            ("struck", r.struck.is_some()),
            ("snapped", r.booms[0].1),
            ("through", r.booms[0].1 && r.car.1 > 0.0),
            ("open", r.lights == Lights::Dark && r.train.1 < 0.0),
            ("over", over),
        ];
        for (name, met) in now {
            if met && out.iter().all(|(was, _)| *was != name) {
                println!("{driver:?} {name}: {r:.2?}");
                out.push((name, r));
            }
        }
        if over {
            return move |name| out.iter().find(|(n, _)| *n == name).map(|(_, r)| *r);
        }
    }
}

/// Amber for 5 s, red, the booms down some 15 s after, and the train there 37 s after the first amber. A car that stops for it stands its nose 7 m short of the
/// track, and goes on once the pumps have the barriers up again.
#[test]
fn a_crossing_shuts_for_its_train_and_a_car_waits() {
    let at = crosses(Driver::Waits);
    let time = |name: &str| at(name).unwrap().time;
    let first = time("amber");
    assert!((time("red") - first - 5.0).abs() < 0.02 && (13.0..16.0).contains(&(time("down") - time("red"))));
    assert!((time("train") - first - 37.0).abs() < 0.2, "{}", time("train") - first);
    let (stood, over) = (at("train").unwrap().car, at("over").unwrap());
    assert!(stood.0 < 0.01 && (-10.5..-9.0).contains(&stood.1), "{stood:?}");
    assert!(over.car.1 > 30.0 && over.struck.is_none() && !over.booms[0].1 && over.derailed == 0, "{over:?}");
}

/// Its driver sees the car 300 m off and has 405 t brought from 100 km/h to 64 when they strike it, for `v² = 27.8² − 2 · 0.9 · (300 − 1.5 · 27.8)`; the car goes on before
/// the locomotive at its own speed, and the train stays on its rails.
#[test]
fn a_train_strikes_a_car_stuck_on_its_crossing() {
    let at = crosses(Driver::Stuck);
    let (struck, over) = (at("struck").unwrap(), at("over").unwrap());
    let hand = (27.78_f64 * 27.78 - 2.0 * 0.9 * (300.0 - 1.5 * 27.78)).sqrt();
    assert!((struck.struck.unwrap() / hand - 1.0).abs() < 0.05, "{struck:?} against {hand}");
    assert!(over.derailed == 0 && over.train.1 < -50.0, "{over:?}");
}

/// The boom's clamp lets it go, and slows the car by little; the ram throws the stump's counterweight up. The car is across before the train.
#[test]
fn a_car_that_drives_through_a_barrier_breaks_it_off() {
    let at = crosses(Driver::Ignores);
    let (snapped, through, over) = (at("snapped").unwrap(), at("through").unwrap(), at("over").unwrap());
    assert!(through.car.0 > 0.8 * 50.0 / 3.6, "{snapped:?} {through:?}");
    assert!(over.struck.is_none() && !over.booms[1].1, "{over:?}");
}

/// Over a track that crosses its own on a 190 m curve. At a right angle a gap is 41 mm and nothing can come of it. At 1 in 8 the check rails lead the wagon over, and taken up it picks a nose. At 1 in 20
/// nothing holds a wheelset for 0.8 m of the obtuse crossing's gap, check rails or no, and it picks one too: such crossings are built with rails that move.
#[test]
fn a_wagon_crosses_another_track_that_is_not_too_flat() {
    for (angle, [with, without]) in
        [(Angle::Square, [true, true]), (Angle::Eighth, [true, false]), (Angle::Twentieth, [false, false])]
    {
        for (checked, holds) in [(true, with), (false, without)] {
            let mut s = Diamond::new(angle).unwrap();
            if !checked {
                s.lift_checks();
            }
            while !s.step() {}
            let r = s.reading();
            println!("{angle:?}, checked {checked}: {r:?}");
            assert_eq!((r.checked, r.derailed == 0, r.picked == 0), (checked, holds, holds), "{angle:?}: {r:?}");
        }
    }
}
