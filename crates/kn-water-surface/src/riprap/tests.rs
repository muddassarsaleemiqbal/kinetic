use kn_units::{MetersPerSecond, Radians};

use super::*;

const PIER: Pier = Pier { wide: Meters::new(1.2), long: Meters::new(6.0), nose: Nose::Round, skew: Radians::new(0.0) };

fn flood(speed: f64) -> Stream {
    Stream { depth: Meters::new(4.0), speed: MetersPerSecond::new(speed), grain: Meters::new(0.002) }
}

/// 4 m of water at 2.5 m/s at a round nose: `0.692 (1.5 · 2.5)² / (1.65 · 19.613)`, 0.301 m of stone by hand. A square nose asks
/// `(1.7/1.5)²` as much, 0.386; a pier by the bank of a straight reach `0.9²`, 0.244; one in the main current at a sharp bend `1.7²`, 0.869.
/// The authority's own tested apron, 306 mm of stone in 3.06 m of water, is what the rule asks there for 2.5 m/s.
#[test]
fn the_stone_is_the_size_the_highway_rule_asks() {
    let river = flood(2.5);
    let round = stone(&river, &PIER, Place::Open).value();
    let square = stone(&river, &Pier { nose: Nose::Square, ..PIER }, Place::Open).value();
    println!("{round:.3} m at a round nose, {square:.3} at a square one");
    assert!((round - 0.301).abs() < 0.002 && (square - 0.386).abs() < 0.002);
    assert!((stone(&river, &PIER, Place::Bank).value() - 0.244).abs() < 0.002);
    assert!((stone(&river, &PIER, Place::Bend).value() - 0.869).abs() < 0.003);
    let tested = Stream { depth: Meters::new(3.06), ..river };
    println!("{:.3} m where the authority laid 0.306", stone(&tested, &PIER, Place::Open).value());
    assert!((stone(&tested, &PIER, Place::Open).value() - 0.306).abs() < 0.01);
    assert!(stone(&flood(0.0), &PIER, Place::Open).value().abs() < 1e-12);
}

/// The rule's apron reaches two pier widths all round, 2.4 m here, and more where the flow comes askew at a long pier: 15° on a pier five
/// times as long as it is wide makes it `(cos 15° + 5 sin 15°)^0.65` as wide, 1.69. It lies three stones thick, 0.90 m, and half as much
/// again, 1.35, where it is tipped in under water.
#[test]
fn it_reaches_two_widths_and_lies_three_stones_thick() {
    let river = flood(2.5);
    let apron = Apron::asked(&river, &PIER, Place::Open, false);
    let tipped = Apron::asked(&river, &PIER, Place::Open, true);
    println!(
        "{:.2} m out, {:.2} m thick, {:.2} tipped in",
        apron.reach.value(),
        apron.thick.value(),
        tipped.thick.value()
    );
    assert!((apron.reach.value() - 2.4).abs() < 1e-9 && (apron.thick.value() - 0.903).abs() < 0.01);
    assert!((tipped.thick.value() / apron.thick.value() - 1.5).abs() < 1e-9);
    let askew = reach(&Pier { skew: Radians::new(15.0_f64.to_radians()), ..PIER }).value();
    assert!((askew / 2.4 - 1.69).abs() < 0.01, "{askew}");
    assert!((apron.short(&river, &PIER, Place::Open) - 1.0).abs() < 1e-9 && apron.filter);
}

/// An apron built to the rule keeps the bed at the pier while the flood runs: the river would have dug 2.71 m there in a day and a half,
/// and digs nothing. Stone half the size the rule asks goes in that time, and the hole comes back as if there had been no apron.
#[test]
fn small_stone_washes_out_and_the_hole_comes_back() {
    let river = flood(2.5);
    let whole = river.takes(PIER.wide).value();
    let (mut kept, mut lost) =
        (Apron::asked(&river, &PIER, Place::Open, true), Apron::asked(&river, &PIER, Place::Open, true));
    lost.stone = Meters::new(0.5 * lost.stone.value());
    let (mut under, mut bare) = (Hole::default(), Hole::default());
    let (mut over, mut digs) = (Hole::default(), Hole::default());
    let step = Seconds::new(whole / 400.0);
    for _ in 0..400 {
        for (apron, hole) in [(&mut kept, &mut under), (&mut lost, &mut over)] {
            apron.step(&river, &PIER, Place::Open, Meters::new(0.0), step);
            apron.lets(hole, &river, &PIER, step);
        }
        digs.step(&river, &PIER, step);
        bare = digs;
    }
    println!(
        "{:.0} h: kept {:.2} gone, {:.2} m deep; small stone {:.2} gone, {:.2} m deep; bare {:.2} m",
        whole / 3_600.0,
        kept.gone,
        under.deep.value(),
        lost.gone,
        over.deep.value(),
        bare.deep.value()
    );
    assert!(kept.gone.abs() < 1e-9 && under.deep.value().abs() < 1e-9);
    assert!(lost.gone > 0.99 && over.deep.value() > 0.5 * bare.deep.value());
    assert!((bare.deep.value() - 2.71).abs() < 0.05);
}

/// The edge is where a good apron goes: the hole that moves out to it undercuts it. One three stones thick, 0.90 m, is undercut where the
/// bed round it falls 1.2 m, and two thirds of it go over twice the hole's own time; the same apron tipped in under water, 1.35 m thick,
/// is not reached at all.
#[test]
fn the_edge_is_where_it_fails() {
    let river = flood(2.5);
    let whole = river.takes(PIER.wide).value();
    let (mut dry, mut tipped) =
        (Apron::asked(&river, &PIER, Place::Open, false), Apron::asked(&river, &PIER, Place::Open, true));
    let around = Meters::new(1.2);
    assert!(dry.edged(around) && !tipped.edged(around));
    let step = Seconds::new(whole / 200.0);
    for _ in 0..400 {
        dry.step(&river, &PIER, Place::Open, around, step);
        tipped.step(&river, &PIER, Place::Open, around, step);
    }
    println!("{:.2} of the dry-laid apron gone, {:.2} of the one tipped in", dry.gone, tipped.gone);
    assert!(dry.gone > 0.5 && tipped.gone.abs() < 1e-9);
}

/// Without a filter the bed washes up between the stones, and such an apron loses three tenths of itself over the time the bare hole takes.
#[test]
fn without_a_filter_the_bed_washes_up_through_it() {
    let river = flood(2.5);
    let mut bare = Apron { filter: false, ..Apron::asked(&river, &PIER, Place::Open, true) };
    let whole = river.takes(PIER.wide).value();
    let step = Seconds::new(whole / 100.0);
    for _ in 0..100 {
        bare.step(&river, &PIER, Place::Open, Meters::new(0.0), step);
    }
    println!("{:.3} of it gone", bare.gone);
    assert!((bare.gone - WINNOWS).abs() < 1e-9);
}
