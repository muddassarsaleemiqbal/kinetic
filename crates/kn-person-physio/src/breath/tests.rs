//! Bad air against the published tables.

use super::*;

/// What a resting adult moves: 100 W of metabolism is 7 litres of air a minute, and working at 400 W is four times that.
#[test]
fn how_hard_they_breathe_follows_their_own_work() {
    let litres = |watts: f64| PER_LITRE * watts / OXYGEN * 60.0;
    println!("{:.1} l/min at rest, {:.1} working", litres(100.0), litres(400.0));
    assert!((litres(100.0) - 7.2).abs() < 0.2 && (litres(400.0) / litres(100.0) - 4.0).abs() < 1e-9);
}

/// A suppression system let off in a sealed container: the design's own case. Carbon dioxide floods in, the oxygen falls
/// with it, and the person inside is warned before 19.5 % and muddled by 16 %, where their judgement starts to go.
#[test]
fn thin_air_warns_before_it_muddles_and_faints() {
    let air = |oxygen: f64| Breathed { oxygen, ..Breathed::FRESH };
    let mut lungs = Breathing::fresh();
    let read = |lungs: &mut Breathing, oxygen: f64| {
        lungs.step(air(oxygen), Watts::new(150.0), Seconds::new(1.0));
        lungs.breath()
    };
    let fresh = read(&mut lungs, 0.209);
    let thin = read(&mut lungs, 0.185);
    let muddling = read(&mut lungs, 0.155);
    let fainting = read(&mut lungs, 0.11);
    for (name, breath) in [("fresh", fresh), ("thin", thin), ("muddling", muddling), ("fainting", fainting)] {
        println!(
            "{name}: warned {} muddled {} faint {} out {}, breathing {:.2} times over",
            breath.warned, breath.muddled, breath.faint, breath.out, breath.harder
        );
    }
    assert!(!fresh.warned && thin.warned && !thin.muddled);
    assert!(muddling.muddled && !muddling.faint && fainting.faint && !fainting.out);
    assert!(read(&mut lungs, 0.09).out);
}

/// Carbon dioxide alone does the same: 1 % warns, 3 % doubles the breathing and aches, 5 % is dizziness within the half
/// hour, and 7.5 % puts a person out.
#[test]
fn foul_air_goes_by_the_published_marks() {
    let mut lungs = Breathing::fresh();
    let read = |lungs: &mut Breathing, share: f64| {
        lungs.step(Breathed { carbon_dioxide: share, ..Breathed::FRESH }, Watts::new(150.0), Seconds::new(1.0));
        lungs.breath()
    };
    let [one, three, five, worst] = [0.01, 0.03, 0.05, 0.08].map(|share| read(&mut lungs, share));
    println!(
        "1 %: warned {}; 3 %: muddled {}, breathing {:.1} times over; 5 %: faint {}; 8 %: out {}",
        one.warned, three.muddled, three.harder, five.faint, worst.out
    );
    assert!(one.warned && !one.muddled && three.muddled && !three.faint);
    assert!((three.harder - 2.0).abs() < 0.01 && five.faint && !five.out && worst.out);
}

/// Stewart's equation at 250 W of work, which is 18 litres of air a minute: 500 ppm breathed for half an hour takes a tenth
/// of the haemoglobin, where a headache begins, and 1,200 ppm, the mark NIOSH calls immediately dangerous, takes a quarter
/// of it in the same half hour, short of the three tenths that confuse. In fresh air it goes back with a half-life of
/// 5 hours.
#[test]
fn carbon_monoxide_takes_the_blood_as_stewart_measured() {
    let foul = |ppm: f64| Breathed { monoxide: ppm, ..Breathed::FRESH };
    let half_hour = |ppm: f64| {
        let mut lungs = Breathing::fresh();
        for _ in 0..30 {
            lungs.step(foul(ppm), Watts::new(250.0), Seconds::new(60.0));
        }
        lungs
    };
    let (light, bad) = (half_hour(500.0), half_hour(1_200.0));
    println!(
        "500 ppm: {:.1} % taken, headache {}; 1,200 ppm: {:.1} %, confused {}",
        light.breath().taken,
        light.breath().warned,
        bad.breath().taken,
        bad.breath().muddled
    );
    assert!((light.breath().taken - 10.6).abs() < 0.5 && light.breath().warned && !light.breath().muddled);
    assert!((bad.breath().taken - 26.4).abs() < 0.5 && !bad.breath().muddled && !bad.breath().faint);
    let mut clearing = bad;
    for _ in 0..300 {
        clearing.step(Breathed::FRESH, Watts::new(150.0), Seconds::new(60.0));
    }
    println!("after 5 hours of fresh air: {:.1} %", clearing.breath().taken);
    assert!((clearing.breath().taken / bad.breath().taken - 0.5).abs() < 0.07);
}

/// Jin's rule for seeing in smoke: 3 m where the smoke takes out a metre's worth of light, and a person is warned once it
/// is thick enough to matter.
#[test]
fn smoke_shortens_what_they_can_see() {
    let mut lungs = Breathing::fresh();
    let read = |lungs: &mut Breathing, soot: f64| {
        lungs.step(Breathed { soot, ..Breathed::FRESH }, Watts::new(150.0), Seconds::new(1.0));
        lungs.breath()
    };
    let [thin, thick] = [0.1, 1.0].map(|soot| read(&mut lungs, soot));
    println!(
        "thin smoke: {:.0} m seen, warned {}; thick: {:.0} m, warned {}",
        thin.sees.value(),
        thin.warned,
        thick.sees.value(),
        thick.warned
    );
    assert!((thin.sees.value() - 30.0).abs() < 1e-9 && !thin.warned);
    assert!((thick.sees.value() - 3.0).abs() < 1e-9 && thick.warned);
    assert!(read(&mut lungs, 0.0).sees.value().is_infinite());
}

/// How long they have breathed air that puts a person out, which is what tells a scene they must be dragged out.
#[test]
fn it_counts_how_long_the_air_has_been_past_bearing() {
    let mut lungs = Breathing::fresh();
    let bad = Breathed { oxygen: 0.08, ..Breathed::FRESH };
    for _ in 0..10 {
        lungs.step(bad, Watts::new(150.0), Seconds::new(1.0));
    }
    assert!((lungs.under().value() - 10.0).abs() < 1e-9);
    lungs.step(Breathed::FRESH, Watts::new(150.0), Seconds::new(1.0));
    assert!(lungs.under().value() == 0.0 && !lungs.breath().out);
}
