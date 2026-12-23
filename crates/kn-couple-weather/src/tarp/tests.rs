//! A load of four by two metres under its sheet, in a wind that rises.

use super::*;

const DT: f64 = 1.0 / 240.0;

/// `seconds` in a wind of `speed`: the hardest any rope pulled, N, and what all pulled together on the mean.
fn blown(t: &mut Tarp, speed: f64, seconds: u32) -> (f64, f64) {
    let (mut most, mut all) = (0.0_f64, 0.0);
    for _ in 0..240 * seconds {
        t.step(speed, DT);
        most = most.max(t.hardest());
        all += t.ties.iter().map(|t| t.pull).sum::<f64>() / f64::from(240 * seconds);
    }
    println!(
        "{speed} m/s: {} hold, hardest {most:.0} N, all {all:.0} N, cloth {:.0} N/m, torn {:.1} m, gone {}",
        t.held(),
        t.sheet.pulled(),
        t.sheet.torn(),
        t.gone()
    );
    (most, all)
}

fn highest(t: &Tarp) -> f64 {
    t.sheet.at().iter().map(|p| p.y).fold(0.0, f64::max) - LOAD.2 - LOAD.3
}

/// Tied down all round, a new sheet lies on its load in a calm, lifts off it as the wind rises, and holds in a storm of 40 m/s. What its ropes take on beside what they were tied with goes about as the wind's square, and is no more than the
/// suction on its top by hand, `0.55 q A`, that its weight and their slack side leave them.
#[test]
fn a_new_sheet_holds_in_a_storm() {
    let mut t = Tarp::new(&Cloth::LORRY, |_| true);
    let calm = blown(&mut t, 0.0, 1);
    assert!(highest(&t) < 0.02 && t.held() == 38);
    let [twenty, forty] = [20.0, 40.0].map(|speed| blown(&mut t, speed, 4));
    assert!((0.1..0.4).contains(&highest(&t)) && t.held() == 38 && t.sheet.torn() <= 0.0);
    let suction = 0.55 * 0.5 * AIR * 40.0 * 40.0 * 8.0;
    assert!((0.5..1.3).contains(&((forty.1 - calm.1) / suction)), "{} of {suction}", forty.1 - calm.1);
    assert!(forty.1 - calm.1 > 2.5 * (twenty.1 - calm.1) && forty.0 < 0.4 * EYELET);
}

/// Ten years in the sun and half its ropes: it holds at 20 m/s. From 25 its eyelets go one after the other, it tears and is blown away.
#[test]
fn an_old_sheet_goes_at_thirty() {
    let mut t = Tarp::new(&Cloth::LORRY.after(10.0), |k| k % 4 < 2);
    let ropes = t.held();
    // Rising, as winds do: struck by twenty at once out of a calm, it loses a side.
    [10.0, 15.0, 20.0].into_iter().for_each(|speed| {
        let _ = blown(&mut t, speed, 3);
    });
    assert_eq!(t.held(), ropes);
    let _ = blown(&mut t, 25.0, 5);
    let _ = blown(&mut t, 30.0, 6);
    assert!(t.held() == 0 && t.sheet.torn() > 0.3 && t.gone());
}

/// Tied along one side and its ends, the loose side lifts and beats, and its ropes are snatched harder than those of a whole one.
#[test]
fn a_loose_side_beats() {
    let mut whole = Tarp::new(&Cloth::LORRY, |_| true);
    let mut loose = Tarp::new(&Cloth::LORRY, |k| k >= 26 || k % 2 == 0);
    let [(calm, _), (hard, _)] = [&mut whole, &mut loose].map(|t| blown(t, 30.0, 6));
    assert!(hard > 1.3 * calm && highest(&loose) > 1.5 * highest(&whole) && loose.held() == 25);
}
