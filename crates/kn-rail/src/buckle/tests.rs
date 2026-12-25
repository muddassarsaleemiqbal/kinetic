use super::*;

const INCH: f64 = 0.0254;
/// A pound a run of inch, N/m.
const LB_IN: f64 = 4.448_221_615 / INCH;
/// A degree Fahrenheit's difference, K.
const F: f64 = 5.0 / 9.0;
const TICK: Seconds = Seconds::new(1.0 / 240.0);

/// Warms it from `from` by a kelvin a second up to `most`: how warm it was when it had gone 100 mm aside.
fn heat(panel: &mut Panel, (from, most): (f64, f64), loads: &[Load]) -> Option<f64> {
    let mut at = from;
    while at < most {
        at += 1.0 / 240.0;
        panel.warm(DeltaKelvin::new(at));
        panel.step(TICK, loads);
        if panel.furthest().0.value() > 0.1 {
            return Some(at);
        }
    }
    None
}

/// AREA's 136 lb rail as FRA's reports give it, on ballast that holds `peak` lb/in.
fn american(peak: f64) -> Track {
    let square = INCH * INCH;
    let ballast = Ballast::granite(NewtonsPerMeter::new(peak * LB_IN));
    Track {
        area: SquareMeters::new(13.35 * square),
        inertia: [14.7 * square * square, 94.9 * square * square],
        mass: KilogramsPerMeter::new(20.06 * LB_IN / 9.806_65),
        ..Track::concrete(ballast)
    }
}

/// FRA's misalignment: `δ` at its middle and nothing `half` either side of it.
fn kinked(delta: f64, half: f64, middle: f64) -> impl Fn(Meters) -> Meters {
    move |s| {
        let x = (s.value() - middle) / half;
        Meters::new(if x.abs() < 1.0 { delta * (1.0 - 2.0 * x * x + x.powi(4)) } else { 0.0 })
    }
}

/// A 100 ton hopper wagon and its neighbours with the middle of one over `middle`: 65,750 lb axles 70 in apart under centres 506 in apart.
fn hoppers(middle: f64) -> Vec<Load> {
    let down = Newtons::new(65_750.0 * 4.448_221_615);
    let mut loads = Vec::new();
    for car in [-1.0, 0.0, 1.0] {
        for (bogie, axle) in [(-1.0, -1.0), (-1.0, 1.0), (1.0, -1.0), (1.0, 1.0)] {
            let at = middle + car * 595.0 * INCH + bogie * 253.0 * INCH + axle * 35.0 * INCH;
            loads.push(Load { at: Meters::new(at), down, aside: Newtons::ZERO });
        }
    }
    loads
}

/// FRA's worked example (2013, Tables 3-1 and 3-2): 136 lb rail on concrete sleepers in granite that holds 150 lb/in, 1.5 in out of line over
/// 180 in either way, under a hopper wagon buckles at 172 °F more than it was laid at. Its ballast holds all it can from the first
/// movement on.
#[test]
fn a_hot_track_jumps_aside_where_fras_model_says() {
    let mut track = american(150.0);
    track.ballast.friction = 0.86;
    track.ballast.bearing = Pascals::new(10_000.0 * 6_894.757);
    track.ballast.at = Meters::new(3e-4);
    let mut p = Panel::new(track, Meters::new(120.0), |_| 0.0, kinked(1.5 * INCH, 180.0 * INCH, 60.0));
    let wagons = hoppers(60.0);
    let at = heat(&mut p, (80.0, 110.0), &wagons).unwrap();
    let straight = push(&track, DeltaKelvin::new(at)).value();
    for _ in 0..240 {
        p.step(TICK, &wagons);
    }
    let (gone, place) = p.furthest();
    let left = -2.0 * p.pull(place)[0].value();
    println!(
        "{at:.1} K, theirs {:.1}; {:.2} m at {:.1}, {:.0} kN of {:.0} left",
        172.0 * F,
        gone.value(),
        place.value(),
        left / 1e3,
        straight / 1e3
    );
    assert!((at / (172.0 * F) - 1.0).abs() < 0.02, "{at}");
    assert!((0.4..1.0).contains(&gone.value()) && left < 0.25 * straight, "{gone:?}");
}

/// FRA heated two lengths of wooden sleepered track at Pueblo under trains (1993, Table 4-1): 69 and 80 lb/in, 0.88 and 0.81 in out over 336 and
/// 319 in. At 92 and 100 °F more than they were laid at nothing much moved, and by the report's sums they would go at 117 and 129.
#[test]
fn pueblos_two_tracks_stand_what_they_stood() {
    for (peak, out, long, stood, goes) in [(69.0, 0.88, 336.0, 92.0, 117.0), (80.0, 0.81, 319.0, 100.0, 129.0)] {
        let track = Track { turning: 0.0, ..american(peak) };
        let mut p = Panel::new(track, Meters::new(120.0), |_| 0.0, kinked(out * INCH, 0.5 * long * INCH, 60.0));
        let at = heat(&mut p, (40.0, 90.0), &hoppers(60.0)).unwrap();
        println!("{at:.1} K; stood {:.1}, goes {:.1}", stood * F, goes * F);
        assert!((stood * F..goes * F).contains(&at), "{at}");
    }
}

/// Kerr (*Thermal Buckling of Straight Tracks*, FRA/ORD-78/49, 1978): 132 lb rail held by 900 kg/m aside and 1,000 kg/m along, however far it goes, and 50 K
/// warmer than it was laid keeps 80 of its 202 t once it has buckled.
#[test]
fn a_buckled_track_keeps_the_push_kerr_gives_it() {
    let kilo = 9.806_65;
    let hold = NewtonsPerMeter::new(900.0 * kilo);
    let ballast = Ballast {
        limit: hold,
        at: Meters::new(1e-3),
        along: Pascals::new(20e6),
        grip: NewtonsPerMeter::new(1_000.0 * kilo),
        ..Ballast::granite(hold)
    };
    let square = INCH * INCH;
    let section = SquareMeters::new(12.95 * square);
    let track = Track {
        turning: 0.0,
        area: section,
        inertia: [14.6 * square * square, 88.2 * square * square],
        ..Track::concrete(ballast)
    };
    // An S, as his.
    let line = |s: Meters| {
        let x = (s.value() - 100.0) / 6.0;
        Meters::new(if x.abs() < 2.0 { 0.05 * libm::sin(core::f64::consts::PI * x) * (1.0 - x * x / 4.0) } else { 0.0 })
    };
    let mut p = Panel::new(track, Meters::new(200.0), |_| 0.0, line);
    p.warm(DeltaKelvin::new(30.0));
    let straight = -push(&track, DeltaKelvin::new(50.0)).value() / kilo / 1e3;
    let went = heat(&mut p, (30.0, 50.0), &[]).unwrap();
    for n in 0..2_400 {
        p.warm(DeltaKelvin::new((went + f64::from(n) / 120.0).min(50.0)));
        p.step(TICK, &[]);
    }
    let left = 2.0 * p.pull(Meters::new(100.0))[0].value() / kilo / 1e3;
    println!("went at {went:.1} K; {left:.0} t of {straight:.0}, {:?}", p.furthest());
    assert!((straight / -202.0 - 1.0).abs() < 0.03 && (left / -80.0 - 1.0).abs() < 0.1, "{left}");
}

/// Round a curve the push has a side to go to: out, and sooner.
#[test]
fn a_curve_goes_out_and_sooner() {
    let track = Track::concrete(Ballast::granite(NewtonsPerMeter::new(10e3)));
    let [straight, bent] = [0.0, 1.0 / 400.0].map(|curvature| {
        let mut p = Panel::new(track, Meters::new(120.0), |_| curvature, kinked(-0.02, 5.0, 60.0));
        (
            heat(&mut p, (30.0, 150.0), &[]).unwrap(),
            p.asides().map(Meters::value).fold(0.0, |most: f64, a| if a.abs() > most.abs() { a } else { most }),
        )
    });
    println!("{straight:?} {bent:?}");
    assert!(bent.0 < straight.0 - 5.0 && bent.1 < -0.1, "{straight:?} {bent:?}");
}

/// A weld that lets go at 40 K below what it was laid at: the ends jerk apart by more than the ballast would let them if it went slowly, and with the
/// cold coming on over a rail already broken they part by what the statics give.
#[test]
fn a_rail_broken_in_the_cold_gapes_as_its_ballast_lets_it() {
    let mut track = Track::concrete(Ballast::granite(NewtonsPerMeter::new(12e3)));
    track.ballast.along = Pascals::new(200e6);
    let mut p = Panel::new(track, Meters::new(400.0), |_| 0.0, |_| Meters::ZERO);
    p.warm(DeltaKelvin::new(-40.0));
    p.step(TICK, &[]);
    let pull = p.pull(Meters::new(200.0))[0].value();
    assert!((2.0 * pull + push(&track, DeltaKelvin::new(-40.0)).value()).abs() < 1.0, "{pull}");
    assert_eq!(p.gaps().count(), 0);
    let mut slow = p.clone();
    p.flaw(Meters::new(200.0), 1, Newtons::new(600e3));
    for _ in 0..960 {
        p.step(TICK, &[]);
    }
    slow.warm(DeltaKelvin::new(0.0));
    slow.step(TICK, &[]);
    slow.flaw(Meters::new(200.0), 1, Newtons::new(1e3));
    for n in 0..4800 {
        slow.warm(DeltaKelvin::new(-40.0 * f64::from(n + 1) / 4800.0));
        slow.step(TICK, &[]);
    }
    let gaps: Vec<_> = p.gaps().chain(slow.gaps()).map(|g| g.2.value()).collect();
    let hand = gape(&track, DeltaKelvin::new(40.0)).value();
    println!("{gaps:?}, by hand {hand}; other {:?}", p.pull(Meters::new(200.0)));
    assert!((gaps[1] / hand - 1.0).abs() < 0.05 && (1.2..2.0).contains(&(gaps[0] / hand)), "{gaps:?} {hand}");
}

/// Jointed track of 18 m rails, warmed and cooled. Where the joints are all alike each rail's middle stays, and its ends slide once its push is past the plates' grip `R`,
/// against the ballast's grip `r` along it: by hand the gap shuts by `α ΔT L − R L / (E A) − r L² / (4 E A)`. Shut, it pushes as if it were welded from there on;
/// at its widest the bolts pull as a weld does, and shear in a cold that asks more of them.
#[test]
fn a_jointed_track_grows_into_its_gaps_and_then_pushes() {
    let mut ballast = Ballast::granite(NewtonsPerMeter::new(12e3));
    ballast.along = Pascals::new(200e6);
    let track = Track::concrete(ballast);
    let laid = || {
        let mut p = Panel::new(track, Meters::new(90.0), |_| 0.0, |_| Meters::ZERO);
        for joint in 0..5 {
            for rail in 0..2 {
                p.fish(Meters::new(9.3 + 18.0 * f64::from(joint)), rail, Fish::FOUR);
            }
        }
        p
    };
    let to = |p: &mut Panel, from: f64, warmer: f64| {
        for n in 1..=1_200 {
            p.warm(DeltaKelvin::new(from + (warmer - from) * f64::from(n) / 1_200.0));
            p.step(TICK, &[]);
        }
    };
    let gap = |p: &Panel| p.joints().nth(4).unwrap().2.value();
    let (stiff, long) = (STEEL * track.area.value(), 18.0);
    let (grips, bed) = (Fish::FOUR.grips.value(), 0.5 * ballast.grip.value());
    let held = grips * long / stiff + bed * long * long / (4.0 * stiff);
    let mut hot = laid();
    to(&mut hot, 0.0, 20.0);
    let (shut, hand) = (0.006 - gap(&hot), GROWS * 20.0 * long - held);
    println!("20 K shut it by {:.2} mm, {:.2} by hand", shut * 1e3, hand * 1e3);
    assert!((shut / hand - 1.0).abs() < 0.05, "{shut}");
    let shuts = (0.006 + held) / (GROWS * long);
    to(&mut hot, 20.0, shuts + 20.0);
    let pushes = -hot.pull(Meters::new(45.3))[0].value();
    let welded = grips - 0.5 * push(&track, DeltaKelvin::new(-20.0)).value();
    println!("shut at {shuts:.1} K; 20 K on {:.0} kN, {:.0} by hand", pushes / 1e3, welded / 1e3);
    assert!(gap(&hot) == 0.0 && (pushes / welded - 1.0).abs() < 0.05, "{pushes} {welded}");
    // Cooled again it does not open as it shut: the grip and the ballast hold it the other way.
    to(&mut hot, shuts + 20.0, 0.0);
    assert!((0.0..0.0055).contains(&gap(&hot)), "{}", gap(&hot));
    let mut cold = laid();
    to(&mut cold, 0.0, -45.0);
    println!("at -45 K {:.1} mm, {:.0} kN", gap(&cold) * 1e3, cold.pull(Meters::new(45.3))[0].value() / 1e3);
    assert!((gap(&cold) - 0.013).abs() < 1e-9 && cold.gaps().count() == 0);
    to(&mut cold, -45.0, -120.0);
    assert!(cold.gaps().count() > 0, "the bolts held");
}

/// The module's own worked example, so that its words and its arithmetic cannot drift apart: a pair of 60E1 rails
/// warmed 40 K above where they were laid push 1.46 MN, `2 E A α ΔT` with steel's 207 GPa, one rail's 76.7 cm² and
/// 11.5 µm a metre a kelvin.
#[test]
fn a_pair_of_60e1_rails_warmed_forty_kelvin_push_one_and_a_half_meganewtons() {
    let track = Track::concrete(Ballast::granite(NewtonsPerMeter::new(10e3)));
    let pressed = push(&track, DeltaKelvin::new(40.0)).value();
    assert!((pressed / 1.460_675e6 - 1.0).abs() < 1e-5, "{pressed} N");
}
