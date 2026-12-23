use super::*;

/// What it takes empty, W at `rpm`.
fn idles(rpm: f64) -> f64 {
    let omega = rpm * core::f64::consts::PI / 30.0;
    build::EMPTY.1 * omega * omega
}

/// Runs `b` until `done`, for no longer than `seconds`.
fn runs(b: &mut Baler, seconds: f64, mut done: impl FnMut(&Baler) -> bool) {
    let ends = b.time + seconds;
    while !done(b) {
        assert!(b.time < ends, "{:?} at {} s", b.reading(), b.time);
        b.step();
    }
}

/// A swath of 2 kg a metre at 1.5 m/s fills the chamber with 231 kg of hay in 77 s and the time to set off. The PTO gives its most at the bale's end, by the 37.5 kW measured on such balers
/// (Tremblay and others 1997) for a PTO turning 8 % faster, within 5 %, and on the mean their 13.3 kW, within a tenth, which lies within the half of its `2.5 + 1.8 F` kW, `F` t/h, that ASABE D497.5 gives. Netted, the bale drops out behind,
/// some 3 cm wider in its radius, and stays there on level ground while the baler starts the next. On a hill of a quarter it rolls away.
#[test]
fn it_bales_a_swath_and_lets_the_bale_out_behind() {
    let out = |slope: f64| {
        let mut b = Baler::new(slope).unwrap();
        let (mut sum, mut n, mut most, mut from) = (0.0, 0.0, 0.0_f64, None);
        runs(&mut b, 120.0, |b| {
            let (r, p) = (b.reading(), b.pto());
            if r.crop.0 > 0.0 && r.stage == Stage::Baling {
                from.get_or_insert(b.time);
                let power = r.power + idles(p.rotor_rpm);
                (sum, n, most) = (sum + power, n + 1.0, most.max(power));
            }
            r.stage != Stage::Baling
        });
        let took = b.time - from.unwrap();
        runs(&mut b, 40.0, |b| b.reading().out.0 == 1 && b.reading().bale.0 > 10.0);
        (b, [sum / n, most, took])
    };
    let (level, [mean, most, took]) = out(0.0);
    let r = level.reading();
    let (mass, radius, behind) = r.last.unwrap();
    println!(
        "{mass:.0} kg in {took:.1} s, {:.1} kW on the mean, {:.1} at most; {radius:.3} m, {behind:.1} m behind",
        1e-3 * mean,
        1e-3 * most
    );
    assert!((mass - 231.0).abs() < 2.0 && (76.0..81.0).contains(&took) && (0.62..0.63).contains(&radius));
    assert!((most / (37.5e3 * 583.0 / 540.0) - 1.0).abs() < 0.05, "{most} W");
    assert!((mean / (13.3e3 * 583.0 / 540.0) - 1.0).abs() < 0.1, "{mean} W");
    let standard = 1e3 * (2.5 + 1.8 * 10.8);
    assert!((mean / standard - 1.0).abs() < 0.5, "{mean} W against {standard}");
    let moves = |b: &Baler| b.world.velocity(b.lying[0].body).unwrap().0.length();
    assert!(moves(&level) < 0.01 && behind > 3.0 && r.out == (1, 0));
    let (hill, _) = out(0.25);
    assert!(moves(&hill) > 3.0, "{} m/s", moves(&hill));
}

/// A lump of 40 kg blocks its channel and the cam clutch cuts out before anything breaks; the driver has stopped. With the floor down and the PTO off and on again the lump goes through, and it
/// bales on. A bale let out bare falls apart.
#[test]
fn a_lump_blocks_it_until_its_floor_is_dropped_and_a_bare_bale_falls_apart() {
    let mut b = Baler::new(0.0).unwrap();
    b.wrap(0);
    runs(&mut b, 30.0, |b| b.reading().bale.0 > 40.0);
    b.lump();
    runs(&mut b, 5.0, |b| b.pto().rotor_rpm < 100.0);
    let blocked = b.reading();
    println!("blocked: {blocked:?}, {:?}", b.pto());
    assert!(b.pto().cut_out == Some(true) && b.pto().shaft.is_some_and(|(_, off)| !off) && blocked.channel > 150.0);
    runs(&mut b, 5.0, |b| b.reading().along.1 < 0.01);
    b.clear();
    (0..240 * 3).for_each(|_| b.step());
    b.clear();
    runs(&mut b, 30.0, |b| b.reading().along.1 > 1.4);
    assert!(b.reading().channel < 20.0 && b.pto().rotor_rpm > 500.0);
    runs(&mut b, 100.0, |b| b.reading().out != (0, 0));
    assert_eq!(b.reading().out, (0, 1));
}

/// Its PTO shaft is straight at work. The driver stops and turns the tractor on the spot with the PTO on: the shaft bends at both ends, by the triangle its joints make with the hitch, and runs unevenly, twice a turn. Between joints bent by
/// `a` and `b` it runs from `cos a` to `1 / cos a` of the stub's speed. Turned sharply, that shakes the baler's rotors through the shaft until the cam clutch cuts out, and the baler stands. Straight again, the PTO off and on, it bales on.
#[test]
fn turned_sharply_with_the_pto_on_its_clutch_cuts_out() {
    let mut b = Baler::new(0.0).unwrap();
    runs(&mut b, 30.0, |b| b.reading().along.1 > 1.4);
    let s = b.shaft().unwrap();
    assert!((s.long.0 - 1.1).abs() < 0.02 && s.bent.iter().all(|a| *a < 0.1), "{s:?}");
    for sharp in [false, true] {
        let to = b.turn();
        runs(&mut b, 12.0, |b| (b.heading() - to).abs() < 0.02);
        let ends = b.time + 2.0;
        let mut rates = [f64::INFINITY, 0.0];
        runs(&mut b, 3.0, |b| {
            let s = b.shaft().unwrap();
            rates = [rates[0].min(s.turned.1), rates[1].max(s.turned.1)];
            b.time > ends
        });
        let s = b.shaft().unwrap();
        println!("{rates:.1?} {s:.3?}");
        let wide = (rates[1] / rates[0]) * s.bent[0].cos().powi(2);
        assert!((wide - 1.0).abs() < 0.04 && b.pto().cut_out == Some(sharp), "{wide} {s:?} {:?}", b.pto());
    }
    assert!(b.turn() == 0.0);
    runs(&mut b, 12.0, |b| b.heading().abs() < 0.02);
    b.clear();
    runs(&mut b, 12.0, |b| b.pto().stub_rpm < 1.0);
    b.clear();
    runs(&mut b, 60.0, |b| b.reading().along.1 > 1.4);
    // Straight at work its joints hardly rock, and last thousands of hours even dry: with its boots torn from here on it is some seasons.
    let mass = |b: &Baler| b.reading().bale.0;
    runs(&mut b, 200.0, |b| mass(b) > 200.0);
    let mut hundreds = 0;
    while b.shaft().unwrap().state == kn_couple_machines::PtoState::Whole && hundreds < 200 {
        b.toil(100.0);
        b.step();
        hundreds += 1;
    }
    let s = b.shaft().unwrap();
    println!("{hundreds} hundred hours: {s:?}");
    assert!((3..100).contains(&hundreds) && s.worn[0] >= 1.0 && s.worn[1] < 0.05, "{hundreds} {s:?}");
    // A new one goes on as soon as it stands straight.
    b.clear();
    runs(&mut b, 5.0, |b| b.shaft().unwrap().state == kn_couple_machines::PtoState::Whole);
}
