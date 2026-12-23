//! Banks against published slopes.

use super::{Bank, Holds, Turn};

/// A slope `high` up at `degrees` from `x = 0`, level before and behind it.
fn slope(high: f64, degrees: f64) -> impl Fn(f64) -> f64 {
    move |x| (x * degrees.to_radians().tan()).clamp(0.0, high)
}

const DRY: fn(f64) -> f64 = |_| -1e3;

/// How many times over a dry slope of one soil holds.
fn holds(high: f64, degrees: f64, [cohesion, friction, weight]: [f64; 3]) -> f64 {
    let top = slope(high, degrees);
    let soil = |_: f64, _: f64| Holds { cohesion, friction: friction.to_radians().tan(), weight };
    let bank = Bank { top: &top, table: &DRY, pool: -1e3, soil: &soil };
    let run = high / degrees.to_radians().tan();
    let (circle, safe) = bank.worst([-0.5 * high, 0.3 * run], [run, run + 1.5 * high]).unwrap();
    println!("{high} m at {degrees}°, {cohesion} Pa and {friction}°: {safe:.3} on {circle:.2?}");
    safe
}

/// D. W. Taylor's stability numbers (1937), `c / (F γ H)` for a slope of one soil with the same factor on its friction: a bank with just that much holds once. 60° with none of friction 0.191; 45° with 10°, 0.108, and 15°,
/// 0.083; 60° with 20°, 0.097; 30° with 10°, 0.075.
#[test]
fn slopes_hold_as_taylor_has_them() {
    for (degrees, friction, number) in
        [(60.0, 0.0, 0.191), (45.0, 10.0, 0.108), (45.0, 15.0, 0.083), (60.0, 20.0, 0.097), (30.0, 10.0, 0.075)]
    {
        let safe = holds(8.0, degrees, [number * 18_000.0 * 8.0, friction, 18_000.0]);
        assert!((safe - 1.0).abs() < 0.03, "{degrees}° with {friction}°: {safe}");
    }
}

/// The Australian computer society's first example (P. S. K. Giam and I. B. Donald 1989): 10 m at 2 to 1, 3 kPa, 19.6° and 20 kN/m³, holds once, 0.99 by Bishop's method.
#[test]
fn the_acads_slope_holds_once() {
    let safe = holds(10.0, 0.5_f64.atan().to_degrees(), [3_000.0, 19.6, 20_000.0]);
    assert!((safe - 0.99).abs() < 0.015, "{safe}");
}

/// A clay bank 6 m high at 1.5 to 1 with a reservoir 5 m deep against it holds; let down in a night with the water still in the ground, it does not; drained as well, it does again.
/// Let down slowly or not, no more water stands before it, so it holds less than under a full one.
#[test]
fn a_reservoir_let_down_fast_takes_its_bank() {
    let top = slope(6.0, 33.7);
    let soil = |_: f64, _: f64| Holds { cohesion: 6_000.0, friction: 24.0_f64.to_radians().tan(), weight: 19_500.0 };
    let safe = |pool: f64, table: f64| {
        let table = move |_: f64| table;
        Bank { top: &top, table: &table, pool, soil: &soil }.worst([-3.0, 3.0], [8.0, 17.0]).unwrap().1
    };
    let [full, fast, slow] = [safe(5.0, 5.0), safe(0.0, 5.0), safe(0.0, 0.0)];
    println!("full {full:.2}, let down fast {fast:.2}, slowly {slow:.2}");
    assert!(full > slow && slow > 1.05 && fast < 0.95);
}

/// The slipped bank turns until its head is down and its toe out, and as much ground comes up as goes down.
#[test]
fn it_turns_until_it_lies_and_loses_nothing() {
    let top = slope(6.0, 45.0);
    let soil = |_: f64, _: f64| Holds { cohesion: 9_000.0, friction: 0.0, weight: 18_000.0 };
    let bank = Bank { top: &top, table: &DRY, pool: -1e3, soil: &soil };
    let (circle, safe) = bank.worst([-3.0, 1.0], [6.0, 15.0]).unwrap();
    let mut turn = Turn::default();
    let mut time = 0.0;
    for _ in 0..240 * 60 {
        let now = |x: f64| turn.lies(&circle, slope(6.0, 45.0), x);
        let balance = Bank { top: &now, table: &DRY, pool: -1e3, soil: &soil }.balance(&circle, [0.5, 1.0]);
        turn.step(&circle, &balance, 1.0 / 240.0);
        time += 1.0 / 240.0;
        if turn.rate <= 0.0 && time > 1.0 {
            break;
        }
    }
    let step = 0.01;
    let moved: f64 = (-1_000..3_000)
        .map(|n| f64::from(n) * step)
        .map(|x| (turn.lies(&circle, slope(6.0, 45.0), x) - top(x)) * step)
        .sum();
    let whole: f64 = (-1_000..3_000)
        .map(|n| f64::from(n) * step)
        .map(|x| (turn.lies(&circle, slope(6.0, 45.0), x) - top(x)).abs() * step)
        .sum();
    let head = top(circle.ends[1] - 0.6) - turn.lies(&circle, slope(6.0, 45.0), circle.ends[1] - 0.6);
    println!(
        "{safe:.2} on {circle:.2?}: {:.1}° in {time:.1} s, its head {head:.2} m down; {moved:.3} of {whole:.2} m² out",
        turn.angle.to_degrees()
    );
    assert!(safe < 1.0 && head > 0.3 && moved.abs() < 0.05 * whole);
}
