//! The four stations against hand figures: Klingel's wavelength, the films' friction, Nadal's limit and the parted
//! bogies.

use super::{Climb, Leaves, Load, Ride, Riding, Rode, Sway, Tread, Turnout};
use crate::traction::train::profile::RADIUS;
use kn_rail::creep::Railhead;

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

#[test]
fn a_worn_wheelset_derails_at_speed_and_runs_on_the_bed() {
    let mut s = Sway::new(40.0, Tread::Hollow).unwrap();
    let mut left = 0;
    let (mut low, mut high) = (f64::MAX, 0.0_f64);
    while left < 2 * RATE {
        assert!(!s.step());
        left += u32::from(s.reading().derailed);
        if left > RATE {
            (low, high) = (low.min(s.front().y), high.max(s.front().y));
        }
    }
    // Its axle stands 0.46 + 0.028 − 0.172 = 0.316 m high on the sleepers, a flange's tip and a rail's height lower than
    // on the rails. A second after it is thrown off, it cuts into their edges as it strikes them and hops from one to
    // another, never back up to the rails.
    let speed = s.reading().speed;
    println!("on the sleepers at {low:.3} to {high:.3} m, down to {speed:.1} m/s");
    assert!(low > 0.27 && low < 0.33 && high < RADIUS, "{low} to {high}");
    assert!((30.0..38.5).contains(&speed), "{speed}");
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
