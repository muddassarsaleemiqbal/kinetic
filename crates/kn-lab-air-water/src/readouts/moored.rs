//! Bench 4's boats that lie to something: at anchor, weighing, in a sea and adrift.

use kn_stress::air_water::{Adrift, Against, Anchorage, Fireboat, Heaving, Plays, Roadstead, Snatch};

use super::{Line, judged, plain};

/// Bench 4's boats at anchor.
pub(super) fn anchorage(rig: &Anchorage) -> (String, Vec<Line>) {
    let title =
        format!("Bench 4, two 8 t boats at anchor in 8 m, {:.0} m/s of wind (Enter: pay out chain)", rig.wind());
    let lines = rig.lies().map(|l| {
        let ([out, dragged], h) = (l.out, l.holds);
        let does = if h.drags { "DRAGGING" } else { "held" };
        judged(
            format!(
                "{out:.0} m out, {:.0} m on the bed: {:.2} of {:.2} kN at the anchor, chain {:.0} degrees up, {does}, {dragged:.0} m so far",
                h.chain.lies.value(),
                h.pull.value() / 1e3,
                h.most.value() / 1e3,
                h.chain.lifts.value().to_degrees(),
            ),
            !h.drags,
        )
    });
    (title, lines.collect())
}

/// Bench 4's boat that weighs her anchor.
pub(super) fn heaving(rig: &Heaving) -> (String, Vec<Line>) {
    let against = match rig.against {
        Against::Breeze => "in a breeze",
        Against::Gale => "in a gale",
        Against::Rock => "with her anchor under a rock",
    };
    let title = format!("Bench 4, a boat weighs her anchor {against} (Enter: the next)");
    let r = rig.reading();
    let anchor = match (r.home, r.aweigh) {
        (true, _) => "home on its roller",
        (_, true) => "AWEIGH, coming up",
        _ => "holds the bed",
    };
    let w = r.windlass;
    let lines = vec![
        plain(format!("{:.0} m/s of wind; the anchor {anchor}", r.wind)),
        plain(format!(
            "{:.1} m of chain out, it pulls {:.2} kN, her bow {:.1} degrees down",
            r.out,
            1e-3 * r.pulls,
            r.dips.to_degrees()
        )),
        judged(
            format!(
                "the windlass brings in {:.1} m/min; its motor turns at {:.0} rev/min on {:.0} A",
                60.0 * w.comes.value(),
                w.motor.value() * 9.549_3,
                w.draws.value()
            ),
            w.draws.value() < 150.0,
        ),
        judged(
            (if r.tripped { "its breaker has TRIPPED: the stopper holds the chain" } else { "its breaker is in" })
                .to_owned(),
            !r.tripped,
        ),
        judged(format!("batteries {:.1} V", r.volts), r.volts > 11.5),
    ];
    (title, lines)
}

/// Bench 4's boats at anchor in a short sea.
pub(super) fn snatch(rig: &Snatch) -> (String, Vec<Line>) {
    let lines = rig.rides().map(|r| {
        let [dragged, snatched] = r.plucked;
        let on = if r.nylon { "on 8 m of nylon" } else { "on her chain" };
        judged(
            format!(
                "{on}: {:.2} kN of {:.2} that her anchor holds, {:.2} at the hardest; it has come {dragged:.1} m",
                r.holds.force.length() / 1e3,
                r.holds.most.value() / 1e3,
                snatched / 1e3
            ),
            !r.holds.drags,
        )
    });
    ("Bench 4, two 8 t boats at anchor in a short sea (Enter: hook nylon on the chain)".to_owned(), lines.collect())
}

/// Bench 4's boats adrift in a gale.
pub(super) fn adrift(rig: &Adrift) -> (String, Vec<Line>) {
    let lines = rig.lies().map(|l| {
        let [off, heels, most, drifts] = l.lies;
        let [off, heels, most] = [off, heels, most].map(f64::to_degrees);
        let on = l.pull.map_or_else(
            || "nothing out".to_owned(),
            |pull| format!("a 12 ft sea anchor pulling {:.1} kN", pull / 1e3),
        );
        judged(
            format!(
                "{on}: {off:.0} degrees off the sea, heeled {heels:.0}, {most:.0} at the most, drifting {drifts:.1} m/s"
            ),
            off < 45.0,
        )
    });
    ("Bench 4, two 8 t boats adrift in a gale (Enter: stream a sea anchor)".to_owned(), lines.collect())
}

/// Bench 4's boats at anchor in a swell.
pub(super) fn roadstead(rig: &Roadstead) -> (String, Vec<Line>) {
    let [high, period] = rig.swell();
    let mut lines = Vec::new();
    for (l, how) in rig.lies().zip(["one anchor, lying to the wind", "a second anchor astern, lying to the swell"]) {
        let [now, most] = l.roll.map(f64::to_degrees);
        lines.push(judged(
            format!("{how}: rolling {now:+.0} degrees, {most:.1} in the mean, {:.1} kN on the chain", l.pull / 1e3),
            most < 4.0,
        ));
    }
    let swell = if rig.comes {
        format!("a {high:.1} m swell every {period:.0} s from a gale 250 km off")
    } else {
        "no swell".to_owned()
    };
    (format!("Bench 4, two 8 t boats at anchor in a breeze, {swell} (Enter: with it or without)"), lines)
}

/// Bench 4's fire boat.
pub(super) fn fireboat(rig: &Fireboat) -> (String, Vec<Line>) {
    let how = match rig.plays {
        Plays::Adrift => "over her bow, her screws stopped",
        Plays::Held => "over her bow, her screws holding her",
        Plays::Abeam => "over her side, her screws stopped",
    };
    let title = format!("Bench 4, an 8 t fire boat plays on a launch adrift, {how} (Enter: the next)");
    let Some(p) = rig.playing() else { return (title, Vec::new()) };
    let ([flow, speed, push], [gone, goes], [struck, moved]) = (p.jet, p.gone, p.launch);
    let heel = p.heel.to_degrees().abs();
    let lines = vec![
        plain(format!("{:.0} L/min at {speed:.0} m/s, pushing back {:.1} kN", 6e4 * flow, push / 1e3)),
        judged(format!("she has gone {gone:.1} m, now at {goes:.2} m/s"), gone < 5.0),
        judged(format!("heeled {heel:.1} degrees"), heel < 5.0),
        plain(format!("the jet pushes the launch with {:.1} kN; it has gone {moved:.1} m", struck / 1e3)),
    ];
    (title, lines)
}
