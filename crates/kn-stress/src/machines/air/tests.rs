//! The site's air: a start, a full line, breakers past what the compressor gives, and a wheel nut.

use super::{SiteAir, Wrenching};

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
    assert!((550.0..820.0).contains(&weak.nut.1) && still.nut.1 / weak.nut.1 < 1.08, "{weak:?} {still:?}");
    let (first, cold) = goes(false, Wrenching::On, 6.0);
    let (strong, _) = goes(false, Wrenching::On, 20.0);
    assert!(
        first.nut.1 > 1.12 * still.nut.1 && strong.nut.1 / first.nut.1 < 1.10 && !strong.nut.2,
        "{first:?} {strong:?}"
    );
    assert!(cold < -10.0, "its exhaust is cold: {cold}, {first:?}");
    let (undone, _) = goes(false, Wrenching::Off, 15.0);
    assert!(undone.nut.0 <= 0.0, "{undone:?}");
}
