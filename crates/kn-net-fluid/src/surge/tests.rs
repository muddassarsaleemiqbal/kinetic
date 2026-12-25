//! The surge against the textbooks: the wave's speed in a steel main, Joukowsky's rise for a valve shut dead,
//! Michaud's for one shut slowly, and what an air vessel takes out of it.

use kn_units::{Meters, MetersPerSecond, Seconds};

use super::{PipeSpec, Surge};

/// The head that drives about 2 m/s through the main: its own friction over 200 m, `f L v² / (2 g D)`.
fn running() -> Surge {
    let spec = PipeSpec::MAIN;
    let Some(mut line) = Surge::new(spec, Meters::new(50.0), MetersPerSecond::new(2.0)) else { panic!("no line") };
    // Let the steady flow settle before the valve is touched.
    for _ in 0..200 {
        line.step();
    }
    line
}

#[test]
fn the_wave_runs_at_1355_m_s_in_a_100_mm_steel_main_and_takes_0_3_s_there_and_back() {
    let spec = PipeSpec::MAIN;
    let a = spec.wave().value();
    assert!((1_340.0..1_370.0).contains(&a), "the wave runs at {a:.0} m/s");
    let back = spec.there_and_back().value();
    assert!((back - 2.0 * 200.0 / a).abs() < 1e-9 && (0.28..0.31).contains(&back), "{back:.3} s there and back");
    // Joukowsky: 2 m/s stopped dead in that main is 27 bar.
    let rise = spec.joukowsky(MetersPerSecond::new(2.0)).value();
    assert!((26.0e5..28.0e5).contains(&rise), "{:.1} bar", 1e-5 * rise);
}

#[test]
fn a_valve_shut_dead_gives_the_whole_joukowsky_rise_and_bursts_a_pn_16_main() {
    let mut line = running();
    let was = line.reading().speed;
    assert!(was > 1.0, "it ran at {was:.2} m/s");
    let still = line.reading().pressure;
    line.shut(Seconds::new(0.0));
    // Until the wave is back from the reservoir, 32 steps on: what comes after it parts the column, and its slam is another test's.
    for _ in 0..31 {
        line.step();
    }
    let r = line.reading();
    let rise = r.highest - still;
    let joukowsky = line.spec().joukowsky(MetersPerSecond::new(was)).value();
    assert!(
        (0.97..1.03).contains(&(rise / joukowsky)),
        "the rise was {:.1} bar of {:.1}",
        1e-5 * rise,
        1e-5 * joukowsky
    );
    assert!(r.burst, "a PN 16 main stood {:.1} bar", 1e-5 * r.highest);
}

#[test]
fn shutting_it_over_ten_times_the_waves_own_time_costs_a_tenth_as_much() {
    let mut fast = running();
    let still = fast.reading().pressure;
    fast.shut(Seconds::new(0.0));
    for _ in 0..400 {
        fast.step();
    }
    let mut slow = running();
    let back = slow.spec().there_and_back().value();
    slow.shut(Seconds::new(10.0 * back));
    for _ in 0..1_200 {
        slow.step();
    }
    let (quick, gentle) = (fast.reading().highest - still, slow.reading().highest - still);
    assert!(gentle < 0.3 * quick, "shut slowly it still rose {:.1} bar of {:.1}", 1e-5 * gentle, 1e-5 * quick);
    assert!(!slow.reading().burst, "shut slowly it still burst the main");
}

#[test]
fn an_air_vessel_takes_the_surge_out_of_a_valve_shut_dead() {
    let mut bare = running();
    let still = bare.reading().pressure;
    bare.shut(Seconds::new(0.0));
    for _ in 0..400 {
        bare.step();
    }
    let mut helped = running();
    helped.vessel(0.05);
    helped.shut(Seconds::new(0.0));
    for _ in 0..400 {
        helped.step();
    }
    let (alone, with) = (bare.reading().highest - still, helped.reading().highest - still);
    assert!(with < 0.5 * alone, "the vessel left {:.1} bar of {:.1}", 1e-5 * with, 1e-5 * alone);
}

/// A main with no friction under 50 m, its 2 m/s stopped dead. The wave comes back from the reservoir after `T = 2 L/a` and would pull the
/// valve down as far as it rose, 276 m; the water parts there instead and stands at its vapour's −10.11 m. It then runs off from the valve
/// at `2 − c`, `c = g (50 + 10.11)/a` = 0.4350 m/s, and `2 c` slower each `T`: −1.565, −0.695, 0.175, 1.045, 1.915 m/s. After four of them the
/// hollow is 1.040 m of pipe long, which the fifth fills in 0.543 of a `T`. It is met at 1.915 m/s, `a v/g` = 264.6 m over the vapour's
/// head, and what was still on its way up and back puts `2 × 60.11` on that at the end of the fifth: 374.7 m, over the first surge's 327.
#[test]
fn a_parted_column_comes_together_when_its_hollow_is_filled_and_slams_harder() {
    let spec = PipeSpec { friction: 0.0, ..PipeSpec::MAIN };
    let Some(mut line) = Surge::new(spec, Meters::new(50.0), MetersPerSecond::new(2.0)) else { panic!("no line") };
    line.step();
    line.shut(Seconds::new(0.0));
    let wide = |line: &Surge| line.nodes.last().is_some_and(|n| n.hollow > 0.0);
    let steps = |line: &mut Surge, until: bool| {
        let mut n = 0.0;
        while wide(line) != until && n < 1e4 {
            line.step();
            n += 1.0;
        }
        n * line.beat().value() / line.spec().there_and_back().value()
    };
    let (parts, lasts) = (steps(&mut line, true), steps(&mut line, false));
    for _ in 0..30 {
        line.step();
    }
    let most = line.reading().highest / (998.2 * 9.806_65);
    println!("it parts after {parts:.3} T, for {lasts:.3} T, and slams to {most:.1} m");
    assert!((parts - 1.0).abs() < 0.07 && (lasts - 4.543).abs() < 0.07, "{parts}, {lasts}");
    assert!((most / 374.7 - 1.0).abs() < 0.03, "{most} m");
}
