use super::*;

/// The mower after `seconds` in grass so thick, its screen wiped every minute if `wiped`: its blade's mean speed over the last of
/// them, rpm.
fn mow(m: &mut Mower, grass: f64, seconds: u32, wiped: bool) -> f64 {
    m.meet(grass);
    let mut sum = 0.0;
    for s in 0..seconds {
        if wiped && s % 60 == 0 {
            m.cooling.faults.screen = 0.0;
        }
        for _ in 0..240 {
            m.step();
            sum += m.reading().blade.0 / 240.0 * if s + 30 >= seconds { 1.0 } else { 0.0 };
        }
    }
    println!("{:.2?}", m.reading());
    sum / f64::from(seconds.min(30))
}

/// One pull starts it, and its governor holds the blade within a tenth of its speed from bare air to the thickest grass. Kept clean,
/// twenty minutes of that leave its fins at some 130 to 190 °C and its oil's pressure up.
#[test]
fn a_clean_mower_cuts_all_afternoon() {
    let mut m = Mower::new().unwrap();
    m.pull();
    let bare = mow(&mut m, 0.0, 60, true);
    let thick = mow(&mut m, 1.0, 1200, true);
    let r = m.reading();
    assert!((2_900.0..3_400.0).contains(&bare) && (2_700.0..3_200.0).contains(&thick), "{bare} and {thick} rpm");
    assert!((120.0..190.0).contains(&r.celsius[0]) && r.oil > 0.6 && r.harm == (0.0, false), "{r:?}");
    m.pull();
    let _ = mow(&mut m, 0.0, 10, false);
    assert!(m.reading().blade.0 < 1.0, "it runs on without a spark");
}

/// Its screen left to mat over, it has an eighth of its air left in some five minutes; its oil thins under half a bar, and in a quarter
/// of an hour its bearings seize and the blade stands. Wiped before that, it cools down and goes on.
#[test]
fn a_matted_screen_seizes_it() {
    let mut m = Mower::new().unwrap();
    m.pull();
    let _ = mow(&mut m, 0.8, 900, true);
    let clean = m.reading();
    let _ = mow(&mut m, 0.8, 360, false);
    let r = m.reading();
    assert!(r.air[0] < 0.2 * clean.air[0] && r.celsius[0] > clean.celsius[0] + 15.0, "{r:?} after {clean:?}");
    let _ = mow(&mut m, 0.8, 600, true);
    let wiped = m.reading();
    assert!((wiped.celsius[0] - clean.celsius[0]).abs() < 10.0 && !wiped.harm.1, "{wiped:?}");
    let _ = mow(&mut m, 0.8, 1200, false);
    let r = m.reading();
    assert!(r.harm.1 && r.blade.0 < 1.0, "{r:?}");
}

/// Hosed down it does not start, however often it is pulled, until its lead has dried; nor on a plug three hundred hours old and sooted: at a pull's
/// 700 rpm the magnet gives 14 kV and the soot leaves 5.6 of them, where 9 are needed. A new one, and it goes.
#[test]
fn a_wet_lead_or_a_sooted_plug_will_not_start_it() {
    let pulls = |m: &mut Mower| {
        for _ in 0..3 {
            m.pull();
            m.run(3.0);
            if m.reading().blade.0 > 2_000.0 {
                return true;
            }
            m.pull();
            m.run(1.0);
        }
        println!("{:.2?}", m.reading());
        false
    };
    let mut m = Mower::new().unwrap();
    m.soak();
    assert!(!pulls(&mut m) && m.reading().missed == 0);
    m.engine.lighting.as_mut().unwrap().plugs[0].wet = 0.0;
    assert!(pulls(&mut m), "dried, it starts");
    let mut m = Mower::new().unwrap();
    assert!(m.swap_plug() && !pulls(&mut m));
    let [needs, has] = m.reading().plug.unwrap().last;
    assert!((7.0..12.0).contains(&needs) && (4.0..7.0).contains(&has), "{needs} {has}");
    assert!(!m.swap_plug() && pulls(&mut m), "a new plug, and it starts");
}
