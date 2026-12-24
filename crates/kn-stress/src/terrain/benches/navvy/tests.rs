use super::bench_at;

/// What the panel's own line says, as a test reads it.
struct Said {
    /// What is on the blade and what has been thrown, kg.
    soil: f64,
    thrown: f64,
    /// How far the edge is from where it is aimed, m, and the shaft's rake from its own, rad.
    short: f64,
    off: f64,
    /// How high their middle is over the boards, m.
    high: f64,
}

/// The line as the panel prints it.
fn read(line: &str) -> Option<Said> {
    let before = |mark: &str| -> Option<f64> {
        let (left, _) = line.split_once(mark)?;
        left.rsplit(' ').next()?.parse().ok()
    };
    Some(Said {
        soil: before(" kg on the blade")?,
        thrown: before(" kg thrown")?,
        short: before(" cm and")? / 100.0,
        off: before("° from where")?.to_radians(),
        high: before(" m over the boards")?,
    })
}

/// Somebody digs the whole hole, three bites at each of its two places, on bent knees and without going down (§1270). Every bite is thrown before the next goes in, a first one a kilogram at
/// least, the smallest from under the first ones, 0.3 kg and more, read here to 0.1. From three starts a millimetre apart, for how much each brings up hangs on how the last one left the
/// hole: 6.5 to 10.5 kg in all from sixteen starts (§1442). The blade never has more on it than it holds: its dish and the heap over it, about 3.4 kg of loam, in the ground as out of it (§1117; twice that is let pass, for what is
/// on its way off). It comes down where it is aimed (§1116), and with the hole dug they stand there with the shovel in their hands.
#[test]
fn somebody_digs_a_hole_and_stays_on_their_feet() {
    std::thread::scope(|s| {
        for k in 0..3 {
            s.spawn(move || digs(1e-3 * f64::from(k)));
        }
    });
}

/// They dig it with their plank `x` m further on.
fn digs(x: f64) {
    let mut site = bench_at(x);
    let (mut most, mut low) = (0.0_f64, f64::INFINITY);
    // How far the edge is from its place, m, and the shaft from its rake, rad, as it comes down.
    let mut down = (0.0_f64, 0.0_f64);
    let mut thrown = [0.0; 6];
    let mut last = String::new();
    for _ in 0..240 * 75 {
        site.step();
        let line = site.describe().join("; ");
        let Some(said) = read(&line) else { continue };
        (most, low) = (most.max(said.soil), low.min(said.high));
        let stroke = (1..=6).find(|n| line.contains(&format!("stroke {n} of")));
        if let Some(t) = stroke.and_then(|n| thrown.get_mut(n - 1)) {
            *t = said.thrown;
        }
        if line.contains("coming down") {
            down = (said.short, said.off);
        }
        if line.contains("pushing in") && last.contains("coming down") {
            assert!(
                down.0 < 0.08 && down.1 < 0.15,
                "the edge came down {:.2} m from its place, {:.2} rad off its rake: {last}",
                down.0,
                down.1
            );
        }
        last = line;
    }
    println!(
        "{last}\nmost on the blade {most:.1} kg, thrown by each stroke's end {thrown:.1?} kg, their middle never under {low:.2} m"
    );
    assert!(last.contains("the hole is dug") && !last.contains("out of their hands"), "{last}");
    assert!(low > 0.7, "their middle came down to {low:.2} m");
    assert!(most <= 6.8, "the blade held {most:.1} kg, more than a blade holds");
    assert!(thrown[0] > 1.0 && thrown.windows(2).all(|w| w[1] > w[0] + 0.15) && thrown[5] > 6.0, "{thrown:.1?} kg");
}
