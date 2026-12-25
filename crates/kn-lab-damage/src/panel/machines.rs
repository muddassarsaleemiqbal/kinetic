//! Bench 1's lines: the testing machine and what else is pulled, tipped and wound there.

use bevy::prelude::*;
use kn_stress::damage::{
    Drooped, Gauge, Pulled, Sectioned, Snapped, Studded, TestingMachine, Tipped, Toppled, Whipped, Wound,
};
use kn_structure::Bolted;

use super::{PLAIN, alloyed, racked, tipped};

/// Bench 1's lines.
pub(super) fn machine_lines(machine: &TestingMachine) -> Vec<(String, Color)> {
    let (title, lines): (&str, Vec<String>) = match machine.gauge() {
        Gauge::Bend { force, tip, plastic, hinged, released } => {
            let state = if released {
                format!("let go: it keeps a {:.0} mm bend", tip * 1e3)
            } else if hinged {
                "the root's plastic hinge has formed".to_owned()
            } else {
                "elastic".to_owned()
            };
            let lines = vec![
                format!("tip force {:.1} kN, tip down {:.0} mm\n", force / 1e3, tip * 1e3),
                format!("root's plastic turn {:.1} degrees; {state}\n", plastic.to_degrees()),
            ];
            ("bend: a 1 m SHS 100x5 cantilever, its tip pushed down", lines)
        }
        Gauge::Press { force, resistance, bow } => {
            let state = bow.map_or_else(|| "straight".to_owned(), |b| format!("buckled, bowed {:.0} mm", b * 1e3));
            let lines = vec![
                format!("ram {:.1} kN of its buckling resistance {:.1} kN\n", force / 1e3, resistance / 1e3),
                format!("{state}\n"),
            ];
            ("press: a 2 m CHS 60.3x4 column, pin-ended", lines)
        }
        Gauge::Bolt { preload, torque, shear, state } => {
            let state = match state {
                Bolted::Held => "friction holds it",
                Bolted::Slipped => "slipped into bearing on the shank",
                Bolted::Broken => "sheared off",
            };
            let lines = vec![
                format!("tightened to {torque:.0} N m for a {:.1} kN preload\n", preload / 1e3),
                format!("shear {:.1} kN: {state}\n", shear / 1e3),
            ];
            ("bolt: an M12 class 8.8 lap joint in shear", lines)
        }
        Gauge::Weld { force, utilisation, breaks } => {
            let state = if utilisation >= 1.0 { "its throat has broken" } else { "holding" };
            let lines = vec![
                format!("pull {:.1} kN of the {:.1} kN that breaks it\n", force / 1e3, breaks / 1e3),
                format!("throat at {:.0} % of its strength: {state}\n", utilisation * 100.0),
            ];
            ("weld: a 4 mm fillet, 100 mm long, pulled across", lines)
        }
        Gauge::Jib(jib) => {
            let state = if jib.down { "it has folded and swung down" } else { "standing" };
            let lines = vec![
                format!(
                    "pull at the head {:.1} kN, head down {:.0} mm (drawn ten times)\n",
                    jib.pull / 1e3,
                    jib.sunk * 1e3
                ),
                format!("buckled {}, bowed {:.0} mm at most: {state}\n", jib.buckled, jib.bow * 1e3),
            ];
            ("jib: twelve 1 m bays of tube, pulled down at the head", lines)
        }
        Gauge::Skin(skin) => {
            let state = if skin.hole > 0.0 { "torn through" } else { "whole" };
            let lines = vec![
                format!("last blow {:.0} J, the sheet has taken {:.0} J\n", skin.blow, skin.work),
                format!("dent {:.0} mm, hole {:.0} cm\u{b2}: {state}\n", skin.dent * 1e3, skin.hole * 1e4),
            ];
            ("skin: 0.7 mm door steel, a 7 kg ball twice as hard each time", lines)
        }
        Gauge::Tip(tip) => tipped(&tip),
        Gauge::Alloy(tubes) => alloyed(&tubes),
        Gauge::Door(door) => racked(&door),
        Gauge::Sections(beams) => {
            ("sections: six steel beams of one weight, a metre out from the wall", section_lines(&beams))
        }
        Gauge::Unheld(beams) => {
            ("unheld: seven steel beams three metres out from the wall, nothing beside them", unheld_lines(&beams))
        }
        Gauge::Giving(all) => {
            ("giving: two ladder frames of one weight on three posts each, and a boom with 900 kg", giving_lines(&all))
        }
        Gauge::Lashed(deck) => ("lashed: a deck that tips under three crates of a tonne", lashed_lines(&deck)),
        Gauge::Rigged(gear) => ("rigged: lifting gear for a tonne, pulled until it gives", rigged_lines(&gear)),
        Gauge::Seizing(nuts) => ("seizing: three M12 nuts done up to 56 N m and off again", seizing_lines(&nuts)),
        Gauge::Snapping(arms) => ("snapping: arms of one section pushed down, posts pressed", snapping_lines(&arms)),
        Gauge::Parting(ropes) => ("parting: three ropes drawn from their posts until they part", parting_lines(&ropes)),
        Gauge::Wound(two) => ("two winches with 2 t each: one rope put on under load, one by hand", wound_lines(&two)),
    };
    let mut out = vec![(format!("Bench 1, testing machine; {title}\n"), PLAIN)];
    out.extend(lines.into_iter().map(|l| (l, PLAIN)));
    out.push(("Tab station  R again  1-7 benches  F3 panel".to_owned(), PLAIN));
    out
}

/// What the six beams of the sections' station have done.
fn section_lines(beams: &Sectioned) -> Vec<String> {
    let how = |n: usize| match (beams.off_at.get(n), beams.bent_at.get(n)) {
        (Some(Some(at)), _) => format!("torn off at {:.0} kN", at / 1e3),
        (_, Some(Some(at))) => format!("bending since {:.0} kN", at / 1e3),
        _ => "straight".to_owned(),
    };
    vec![
        format!("{:.0} kN at each end; I-beam on edge: {}; laid flat: {}\n", beams.load / 1e3, how(0), how(1)),
        format!("box: {}; solid bar: {}\n", how(2), how(3)),
        format!("loaded off to a side, I-beam: {}; box: {}\n", how(4), how(5)),
    ]
}

/// What the seven long beams have done.
fn unheld_lines(beams: &Toppled) -> Vec<String> {
    let how = |n: usize| match (beams.off_at.get(n), beams.gave_at.get(n), beams.rolled.get(n)) {
        (Some(Some(at)), _, _) => format!("torn off at {:.1} kN", at / 1e3),
        (_, Some(Some(at)), Some(&roll)) if roll != 0.0 => format!("tipped over at {:.1} kN", at / 1e3),
        (_, Some(Some(at)), _) => format!("bending since {:.1} kN", at / 1e3),
        _ => "straight".to_owned(),
    };
    vec![
        format!(
            "{:.1} kN at each end; I-beam held all along: {}; with nothing: {}\n",
            beams.load / 1e3,
            how(0),
            how(1)
        ),
        format!("flat bar on edge: {}; angle: {}; hat: {}\n", how(2), how(3), how(4)),
        format!("channel, loaded behind its web: {}; at its middle: {}\n", how(5), how(6)),
    ]
}

/// How far the frames' free corners and the boom's tip hang.
fn giving_lines(all: &Drooped) -> Vec<String> {
    vec![
        format!("the corner in the air hangs {:.0} mm on open channels, ", all.open * 1e3),
        format!("{:.0} mm on closed boxes\n", all.closed * 1e3),
        format!("the boom's tip hangs {:.0} mm\n", all.tip * 1e3),
    ]
}

/// What the crates on the tipping deck have done.
fn lashed_lines(deck: &Tipped) -> Vec<String> {
    let how = |n: usize| match deck.went_at.get(n) {
        Some(Some(at)) => format!("slid at {:.0} degrees", at.to_degrees()),
        _ => "stays".to_owned(),
    };
    let [_, slack, tight] = deck.pulls;
    vec![
        format!("deck at {:.0} degrees; no strap: {}\n", deck.slope.to_degrees(), how(0)),
        format!("strap drawn by hand, {:.1} kN: {}\n", slack / 1e3, how(1)),
        format!("strap ratcheted, {:.1} kN: {}\n", tight / 1e3, how(2)),
    ]
}

/// What the lifting gear has done.
fn rigged_lines(gear: &Pulled) -> Vec<String> {
    let how = |n: usize| match gear.gave_at.get(n) {
        Some(Some(at)) => format!("gave at {:.0} kN", at / 1e3),
        _ => "holds".to_owned(),
    };
    vec![
        format!("{:.0} kN on each; shackle in line: {}; at 45 degrees: {}\n", gear.pull / 1e3, how(0), how(1)),
        format!("shackle square across: {}; hook {:.0} % open: {}\n", how(2), gear.opened * 100.0, how(3)),
        format!("wire sling round a drum: {}; over a plate's edge: {}\n", how(4), how(5)),
        format!("6 mm chain, {:.1} % longer: {}\n", gear.stretched * 100.0, how(6)),
    ]
}

/// The nuts' lines.
fn seizing_lines(nuts: &[Studded]) -> Vec<String> {
    let names = ["oiled 8.8 steel", "stainless, dry", "stainless, pasted"];
    let line = |(name, s): (&str, &Studded)| {
        if s.off {
            return format!("{name}: galled, its stud twisted off in round {}\n", s.rounds + 1);
        }
        format!(
            "{name}: round {}, {:.0} N m, clamps {:.0} kN, {:.0} MPa in its threads, {:.0} % galled\n",
            s.rounds + 1,
            s.torque,
            s.clamps / 1e3,
            s.threads.0 / 1e6,
            100.0 * s.threads.1
        )
    };
    names.into_iter().zip(nuts).map(line).collect()
}

/// The arms' and the posts' lines.
fn snapping_lines(arms: &Snapped) -> Vec<String> {
    let arm = |k: usize, name: &str| {
        let (push, down) = (arms.push.get(k).copied().unwrap_or(0.0), arms.down.get(k).copied().unwrap_or(0.0));
        match arms.broke_at.get(k) {
            Some(Some(at)) => format!("{name} arm: snapped at {at:.0} N\n"),
            _ => format!("{name} arm: {push:.0} N on its tip, {:.1} mm down\n", 1e3 * down),
        }
    };
    let post = |k: usize| match arms.crushed_at.get(k) {
        Some(Some(at)) => format!("crushed at {:.0} MPa", at / 1e6),
        _ => format!("holds {:.0} MPa", arms.pressed / 1e6),
    };
    vec![
        arm(0, "steel"),
        arm(1, "cast iron"),
        arm(2, "concrete"),
        format!("pressed end on: cast iron {}, concrete {}\n", post(0), post(1)),
    ]
}

/// What the ropes have done.
fn parting_lines(ropes: &Whipped) -> Vec<String> {
    let how = |n: usize| match ropes.parted.get(n) {
        Some(Some([pull, speed, work])) => {
            format!("parted at {:.0} kN, its ends at {speed:.0} m/s with {:.0} kJ", pull / 1e3, work / 1e3)
        }
        _ => "holds".to_owned(),
    };
    vec![
        format!("{:.0} kN on each; 16 mm wire, new: {}\n", ropes.pull / 1e3, how(0)),
        format!("the same, nine tenths of its bends used: {}\n", how(1)),
        format!("28 mm nylon: {}\n", how(2)),
    ]
}

/// The winches' lines.
fn wound_lines(two: &Wound) -> Vec<String> {
    let mut lines = Vec::new();
    for (i, name) in ["put on under load", "put on by hand"].into_iter().enumerate() {
        let of = |a: &[f64]| a.get(i).copied().unwrap_or(0.0);
        let (high, snatch, bears) = (of(&two.high), of(&two.snatch) / 1e3, of(&two.bears) / 1e3);
        let (sunk, kinks) = two.harm.get(i).copied().unwrap_or((0, 0));
        lines.push(format!(
            "{name}: load {high:.2} m up, hardest pull {snatch:.0} kN, {sunk} turns sunk, {kinks} kinks, bears {bears:.0} kN\n"
        ));
    }
    lines
}
