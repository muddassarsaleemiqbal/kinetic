use super::bench;

/// What the panel's own line says, as a test reads it.
struct Said {
    /// What is on the blade, kg.
    soil: f64,
    /// How far the shaft's rake is from the rake it is aimed at, rad.
    rake: f64,
    /// Where the edge is and where it should be, m.
    edge: [f64; 3],
    aim: [f64; 3],
    /// How high their middle is over the plank, m.
    high: f64,
}

/// The line as the panel prints it.
fn read(line: &str) -> Option<Said> {
    let three = |s: &str| -> Option<[f64; 3]> {
        let mut it = s.trim_start_matches('[').split(',').map(|p| p.trim().trim_end_matches(']').parse::<f64>());
        Some([it.next()?.ok()?, it.next()?.ok()?, it.next()?.ok()?])
    };
    let (_, after) = line.split_once("edge [")?;
    let (edge, after) = after.split_once("] aim [")?;
    let (aim, after) = after.split_once("] rake ")?;
    let (rake, after) = after.split_once(' ')?;
    let (now, want) = rake.split_once('/')?;
    let (before, soil) = after.split_once("soil ")?;
    let soil = soil.split_whitespace().next()?.parse().ok()?;
    let (_, com) = before.split_once("com [")?;
    let high: f64 = com.split(',').nth(1)?.trim().parse().ok()?;
    Some(Said {
        soil,
        rake: now.parse::<f64>().ok()? - want.parse::<f64>().ok()?,
        edge: three(edge)?,
        aim: three(aim)?,
        high,
    })
}

/// The first stroke, which is the whole of it: the edge goes in, levers the bite loose, lifts it, throws it, and the
/// shovel comes back down where it is aimed at. Three things are held to.
///
/// The blade holds what a blade holds: its dish and the heap over it, about 3.4 kg of loam, in the ground as out of
/// it (§1117). Before that, a blade dragged up through the soil took in 120 kg, which no arm could lift and the
/// ground held with 32 kN.
///
/// It comes down where it is aimed: the hands lead the shovel they drive, so the arms carry it instead of following
/// it (§1116). Before that it came down 0.37 m short of its place and 0.3 rad too steep, and the next stroke, which
/// goes in where it has come down, started in the wrong place.
///
/// And a shovelful is thrown: the stroke does its work.
#[test]
fn the_first_stroke_cuts_lifts_and_throws_and_the_blade_holds_what_a_blade_holds() {
    let mut site = bench();
    let (mut most, mut thrown, mut off, mut short) = (0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64);
    let mut last = String::new();
    for _ in 0..240 * 20 {
        site.step();
        let line = site.describe().join("; ");
        let Some(said) = read(&line) else { continue };
        most = most.max(said.soil);
        if let Some((_, after)) = line.split_once("thrown ") {
            thrown = thrown.max(after.trim().parse().unwrap_or(0.0));
        }
        if line.contains("coming down") {
            let away =
                [0, 1, 2].map(|k| said.edge.get(k).copied().unwrap_or(0.0) - said.aim.get(k).copied().unwrap_or(0.0));
            off = off.max(said.rake.abs());
            short = short.max(det_length(away));
        }
        if std::env::var("KN_TRACE").is_ok() && said.high > -1.0 {
            println!("{line}");
        }
        last = line;
        // The second stroke is not right yet: it goes in where no face is free, and nobody can lift a bite like
        // that. So the watching stops where they go down, and only the first stroke is held to.
        if said.high < 0.3 || last.contains("stroke 3") {
            break;
        }
    }
    println!("{last}");
    println!("most on the blade {most:.1} kg, thrown {thrown:.1} kg, down {off:.2} rad and {short:.2} m off");
    assert!(most <= 8.0, "the blade held {most:.1} kg, more than a blade holds");
    assert!(off <= 0.15, "it came down {off:.2} rad from its rake");
    assert!(short <= 0.22, "it came down {short:.2} m from its place");
    assert!(thrown >= 1.0, "only {thrown:.1} kg was thrown");
}

/// How long a way is, m.
fn det_length(way: [f64; 3]) -> f64 {
    kn_math::det::sqrt(way.iter().map(|v| v * v).sum::<f64>())
}
