//! The site's air: a start, a full line, breakers past what the compressor gives, and a wheel nut.

use super::{SiteAir, Unit, Wrenching};

fn running() -> SiteAir {
    let mut s = SiteAir::new().unwrap();
    s.turn_key();
    s.run(60.0);
    s
}

/// The bottle turns the engine over until it fires, and once the line is full the compressor shuts its inlet, idles and has filled the
/// bottle again. With its fuel off the same bottle turns it for some seconds and then no more.
#[test]
fn it_starts_on_its_bottle_and_fills_it_again() {
    let mut s = SiteAir::new().unwrap();
    s.turn_key();
    s.run(3.0);
    let r = s.reading();
    println!("{r:.2?}");
    assert!(r.engine.0 > 900.0 && !r.cranking && r.bottle < 8.0 && r.bottle > 4.0, "{r:?}");
    s.run(60.0);
    let r = s.reading();
    println!("{r:.2?}");
    assert!(r.settled && r.line > 7.5 && r.line < 8.6 && r.bottle > 7.5, "{r:?}");
    assert!((1_300.0..1_500.0).contains(&r.engine.0) && r.delivery.0 < 0.5, "{r:?}");
}

/// Up to six breakers the line holds its pressure and each hits as it should; eight take it down until what they take is what the
/// compressor gives, and hit softer.
#[test]
fn too_many_breakers_starve_them_all() {
    let mut s = running();
    let mut last = f64::MAX;
    for (count, least, most) in [(2, 7.0, 8.5), (6, 6.2, 7.8), (8, 4.0, 6.4)] {
        s.set_breakers(count);
        s.run(40.0);
        let r = s.reading();
        println!("{count}: {r:.2?}, {:.2} m³/min each", s.takes());
        assert!((least..most).contains(&r.line) && r.line < last, "{count}: {r:?}");
        assert!(
            (r.delivery.0 / (s.takes() * f64::from(u32::try_from(count).unwrap())) - 1.0).abs() < 0.05,
            "{count}: {r:?}"
        );
        last = r.line;
    }
    let r = s.reading();
    assert!(r.breakers.3 < 37.0 && r.engine.0 > 1_900.0, "{r:?}");
}

/// On 30 m of thin hose the wrench has some 5 bar while it runs and brings the nut to some 800 N·m, however long it
/// runs; on 10 m of a wider one, to a fifth more in a few seconds, which draws its stud. What it did up it undoes.
#[test]
fn a_thin_hose_makes_a_weak_wrench() {
    let mut s = running();
    let mut goes = |thin: bool, way: Wrenching, seconds: f64| {
        s.wrench(Wrenching::Idle);
        if s.thin() != thin {
            s.swap_lead();
        }
        s.run(3.0);
        s.wrench(way);
        // Its exhaust blows between the hammer's blows: the coldest of the run is what it gives.
        let (from, mut coldest) = (s.reading().time, f64::INFINITY);
        while s.reading().time < from + seconds {
            s.run(0.05);
            coldest = coldest.min(s.reading().wrench.1);
        }
        let r = s.reading();
        println!("thin {thin}, {way:?} for {seconds} s: {r:.1?}, exhaust down to {coldest:.0} °C");
        (r, coldest)
    };
    let (weak, _) = goes(true, Wrenching::On, 20.0);
    let (still, _) = goes(true, Wrenching::On, 20.0);
    assert!(
        (550.0..820.0).contains(&weak.nut.holds[0]) && still.nut.holds[0] / weak.nut.holds[0] < 1.08,
        "{weak:?} {still:?}"
    );
    let (first, cold) = goes(false, Wrenching::On, 6.0);
    let (strong, _) = goes(false, Wrenching::On, 20.0);
    assert!(
        first.nut.holds[0] > 1.12 * still.nut.holds[0]
            && strong.nut.holds[0] / first.nut.holds[0] < 1.10
            && !strong.nut.parted,
        "{first:?} {strong:?}"
    );
    assert!(cold < -10.0, "its exhaust is cold: {cold}, {first:?}");
    let (undone, _) = goes(false, Wrenching::Off, 15.0);
    assert!(undone.nut.clamps <= 0.0, "{undone:?}");
}

/// Behind a unit of its own size the wrench has its 6.3 bar less a little; behind an airbrush's it starves and does the nut up to less. Its bowl
/// fills, drains, and once frozen neither drains nor lets the wrench have its pressure. With no unit the water washes its vanes, and oil brings it back.
#[test]
fn a_small_regulator_starves_it() {
    let does = |unit: Unit| {
        let mut s = running();
        s.fit(unit);
        s.run(30.0);
        s.wrench(Wrenching::On);
        let (mut mean, mut least) = (0.0, f64::MAX);
        for _ in 0..4_800 {
            s.step();
            mean += s.reading().wrench.0 / 4_800.0;
            least = least.min(s.reading().wrench.0);
        }
        println!("{unit:?}: mean {mean:.2} least {least:.2} {:.2?}", s.reading());
        (s.reading(), s)
    };
    let ((bare, _), (large, mut kept), (small, _)) = (does(Unit::None), does(Unit::Large), does(Unit::Small));
    assert!(large.wrench.0 > 5.0 && large.wrench.0 < 6.3 && small.wrench.0 < 0.8 * large.wrench.0);
    assert!(small.nut.holds[0] < 0.87 * large.nut.holds[0] && large.nut.holds[0] < bare.nut.holds[0]);
    assert!(bare.film.0 < 0.95 && large.film.0 > 0.99 && small.bowl.0 > large.bowl.0);
    kept.run(300.0);
    let wet = kept.reading().bowl.0;
    assert!(wet > 0.2, "{wet}");
    assert!(kept.weather());
    kept.run(10.0);
    let iced = kept.reading();
    println!("iced: {iced:.2?}");
    assert!(iced.bowl.2 && kept.drain() == Some(false) && iced.wrench.0 < 0.85 * large.wrench.0);
    assert!(!kept.weather());
    kept.run(1.0);
    assert_eq!(kept.drain(), Some(true));
    kept.run(10.0);
    assert!(kept.reading().bowl.0 < 0.1 && kept.reading().wrench.0 > 5.0 && kept.reading().settled);
}

/// With its regulator stuck open the line climbs to its safety valve, which lets out all that the air end gives and goes on blowing. Painted shut, the pressure climbs
/// on until the engine cannot push any more: a sound bottle stands that. One undrained for twelve years, 0.6 mm of its 3 left,
/// parts at 2 × 360 MPa × 0.6 / 370 = 11.7 bar, and there is no air left to start on.
#[test]
fn a_stuck_regulator_meets_the_safety_valve_or_the_bottle() {
    let run = |seized: bool, years: f64| {
        let mut s = running();
        s.neglect(years);
        assert!(s.stick() && (!seized || s.seize()));
        let (mut most, mut blew, mut was) = (0.0_f64, 0, false);
        for _ in 0..120 * 240 {
            s.step();
            let r = s.reading();
            most = most.max(r.line);
            blew += u32::from(r.vessel.blowing && !was);
            was = r.vessel.blowing;
        }
        let r = s.reading();
        println!(
            "seized {seized}, {years} years: {most:.2} bar, blew {blew} times, {:.0} rpm, {:?}",
            r.engine.0, r.vessel
        );
        (most, blew, s)
    };
    let (most, blew, s) = run(false, 12.0);
    let r = s.reading();
    assert!((10.0..10.5).contains(&most) && blew == 1 && r.line > 9.0 && r.vessel.blowing && r.vessel.burst.is_none());
    let (sound, blew, s) = run(true, 0.0);
    assert!(sound > 12.5 && blew == 0 && s.reading().vessel.burst.is_none());
    let (_, _, mut s) = run(true, 12.0);
    let r = s.reading();
    let ([at, energy, thrown], [ears, glass]) = r.vessel.burst.expect("it bursts");
    assert!((at / 11.68e5 - 1.0).abs() < 0.01, "{at}");
    // 12.7 bar × 0.1 / 0.4 × (1 − (1.013/12.7)^(2/7)) = 163 kJ.
    assert!((energy / 163e3 - 1.0).abs() < 0.02 && (20.0..80.0).contains(&thrown), "{energy} {thrown}");
    assert!((1.5..5.0).contains(&ears) && glass > 2.0 * ears && r.bottle < 0.5, "{r:?}");
    s.turn_key();
    s.run(10.0);
    s.turn_key();
    s.run(5.0);
    assert!(s.reading().engine.0 < 300.0, "{:?}", s.reading());
}

/// A frosty night ices the breakers' exhausts over. The line's air drops its water as it is compressed, and what
/// leaves a tool has expanded back to the air and is far below freezing, so that water freezes at the port. Four
/// breakers at work on a −6 °C night lose a good part of their blow within a few minutes; a mild day thaws them.
#[test]
fn a_frosty_night_ices_the_breakers_up() {
    let mut air = running();
    air.set_breakers(4);
    air.run(20.0);
    let warm = air.reading().breakers;
    assert!(warm.3 > 20.0, "they strike {:.0} J on a mild day", warm.3);
    assert!(air.reading().frost < 1e-6, "they are iced on a mild day");
    assert!(air.weather(), "the night did not come");
    air.run(240.0);
    let iced = air.reading();
    assert!(iced.frost > 0.5, "their exhausts are {:.0} % iced after four minutes", 100.0 * iced.frost);
    assert!(iced.breakers.3 < 0.7 * warm.3, "they still strike {:.0} J of their {:.0}", iced.breakers.3, warm.3);
    assert!(!air.weather(), "the day did not come back");
    air.run(400.0);
    let thawed = air.reading();
    assert!(thawed.frost < 0.1, "they are still {:.0} % iced after six mild minutes", 100.0 * thawed.frost);
    assert!(thawed.breakers.3 > 0.9 * warm.3, "they strike {:.0} J of their {:.0}", thawed.breakers.3, warm.3);
}

/// Ten salted years fill a wheel nut's threads with rust, which binds them by `30 MPa × π d₂² L / 2` = 500 N·m more. Done up by the wrench, it takes its preload's
/// torque and that to undo, more than the wrench's hammer has, and the hammer rattles on it; soaked in oil, half of that is left, and it comes.
#[test]
fn a_rusted_wheel_nut_holds_until_it_is_soaked() {
    let mut s = running();
    let spell = |s: &mut SiteAir, way: Wrenching, time: f64| {
        s.wrench(way);
        s.run(time);
        s.wrench(Wrenching::Idle);
        s.run(5.0);
        let r = s.reading();
        println!("{way:?}: {:?}, last blow {:.0} N·m", r.nut, r.wrench.3);
        r
    };
    assert!(!s.soak_nut());
    // Done up as a lorry's is, to some 600 N·m.
    s.wrench(Wrenching::On);
    while s.reading().nut.holds[0] < 600.0 {
        s.step();
    }
    s.wrench(Wrenching::Idle);
    s.run(5.0);
    let before = s.reading().nut;
    assert!(s.rust_nut());
    s.step();
    let after = s.reading().nut;
    let bond = 30e6 * core::f64::consts::PI * 0.021_03 * 0.021_03 * 0.024 / 2.0;
    assert!((after.holds[1] - before.holds[1] - bond).abs() < 1e-6 * bond && after.rust >= 1.0, "{after:?} {bond}");
    let stuck = spell(&mut s, Wrenching::Off, 20.0);
    assert!(stuck.nut.clamps > 0.99 * before.clamps && stuck.wrench.3 < stuck.nut.holds[1]);
    assert!(s.soak_nut());
    let loose = spell(&mut s, Wrenching::Off, 20.0);
    assert!(loose.nut.clamps <= 0.0 && !loose.nut.parted && loose.nut.rust <= 0.0, "{loose:?}");
}
