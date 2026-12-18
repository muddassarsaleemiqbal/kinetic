//! Bench 5's tank wagon against ST-06, coupled: the slosh's push on a braked wagon, bare and with three baffles.

use super::{Pair, Wagon};

const DT: f64 = 1.0 / 240.0;

/// Brakes a wagon of `baffles` from 10 m/s at 1 m/s² (on at 1 s) and runs 60 s: its stopping distance, the peak of
/// the slosh's push above the steady `m a` of its liquid while it brakes, and the largest push in the last 20 s
/// (stopped and held).
fn stop(baffles: u16) -> (f64, f64, f64, f64) {
    let mut w = Wagon::new(baffles, 10.0, 1.0, 1.0);
    let liquid = w.tank().payload().0.value();
    let steady = liquid * w.braking();
    let (mut over, mut after, mut stopped) = (0.0_f64, 0.0_f64, None);
    for k in 0..(60 * 240) {
        let t = f64::from(k) * DT;
        let push = w.step(t, DT);
        if w.speed() > 0.0 && t >= 1.0 {
            over = over.max(push.abs() - steady);
        }
        if stopped.is_none() && w.speed() <= 0.0 {
            stopped = Some(t);
        }
        if t >= 40.0 {
            after = after.max(push.abs());
        }
    }
    (w.distance(), over / steady, after / steady, stopped.unwrap_or(f64::NAN))
}

/// ST-06 on the wagon: braked from 10 m/s at 1 m/s², the bare barrel's liquid overshoots its steady push (its
/// sloshing mass swinging forward); three baffles cut that overshoot at least threefold, as ST-06's own surge test
/// asks of the barrel alone. Both stop in 10 s ± the slosh's reach (the push averages out over its period) and about
/// 1 + 50 m; stopped, the bare liquid still rocks the held wagon harder than the baffled.
#[test]
fn three_baffles_cut_a_braked_wagons_surge() {
    let (bare_d, bare_over, bare_after, bare_t) = stop(0);
    let (baffled_d, baffled_over, baffled_after, baffled_t) = stop(3);
    println!(
        "bare: {bare_d:.2} m, stopped at {bare_t:.2} s, overshoot {bare_over:.3} of m a, {bare_after:.3} after; \
         3 baffles: {baffled_d:.2} m, {baffled_t:.2} s, {baffled_over:.3}, {baffled_after:.3}"
    );
    assert!(bare_over > 3.0 * baffled_over && bare_over > 0.0, "overshoot {bare_over} bare, {baffled_over} baffled");
    for (d, t) in [(bare_d, bare_t), (baffled_d, baffled_t)] {
        assert!((d - 60.0).abs() < 5.0, "stopped in {d} m");
        assert!((t - 11.0).abs() < 1.5, "stopped at {t} s");
    }
    assert!(bare_after > baffled_after, "stopped, the push {bare_after} bare, {baffled_after} baffled");
}

/// The bench's pair brakes both wagons alike: the bare one's peak push is the larger, and both come to rest.
#[test]
fn the_pair_brakes_together() {
    let mut p = Pair::new(1.0);
    for _ in 0..(20 * 240) {
        p.step();
    }
    let [bare, baffled] = p.peaks();
    assert!(bare > baffled && baffled > 0.0, "peaks {bare} N, {baffled} N");
    assert!(p.wagons().iter().all(|w| w.speed() == 0.0), "both stopped by 20 s");
    assert!((p.braking() - 1.0).abs() < 1e-12 && (p.time() - 20.0).abs() < 1e-9);
}
