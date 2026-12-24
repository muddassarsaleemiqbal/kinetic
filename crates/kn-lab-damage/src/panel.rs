//! The budget panel (F3): the scene, the damage and wear crates' average and worst frame against its budget
//! (`damage-wear.md` §5.2) in green or red, the physics' and networks' share, what has happened in the scene, the last
//! calendar skip and the last determinism check.

use bevy::prelude::*;
use bevy::text::FontSize;
use kn_fatigue::Stage;
use kn_impact::Pane;
use kn_stress::damage::{
    Against, Called, Count, CrashRig, Drooped, FatigueRig, Fighting, FireBay, FireYard, Fitted, Gauge, Hung,
    Instruments, LoomReading, Made, Played, Pulled, Rider, Scene, Sectioned, Sled, Snapped, Stand, Studded,
    TestingMachine, Tipped, Tipping, Toppled, Tubes, Watched, Wheel, Whipped, Workshop, WornYard, Wound, Wreck,
};
use kn_structure::Bolted;

use crate::barrel;
use crate::crane;
use crate::forklift;
use crate::meadow;
use crate::pole;
use crate::shutter;
use crate::sim::{Lab, Rig};
use crate::telehandler;
use crate::whip;

/// Lines the panel holds.
const LINES: usize = 10;
const GREEN: Color = Color::srgb(0.45, 0.95, 0.45);
const RED: Color = Color::srgb(1.0, 0.4, 0.35);
const PLAIN: Color = Color::srgb(0.95, 0.95, 0.9);

/// The panel.
#[derive(Component)]
pub(crate) struct Panel;

/// One of its lines.
#[derive(Component)]
pub(crate) struct PanelLine(usize);

pub(crate) fn spawn(mut commands: Commands) {
    commands
        .spawn((
            Panel,
            Text::new(""),
            TextFont { font_size: FontSize::Px(14.0), ..default() },
            TextColor(PLAIN),
            BackgroundColor(Color::srgba(0.0, 0.0, 0.0, 0.88)),
            Node {
                position_type: PositionType::Absolute,
                top: px(8.0),
                right: px(8.0),
                max_width: percent(82.0),
                padding: UiRect::all(px(6.0)),
                ..default()
            },
        ))
        .with_children(|p| {
            for i in 0..LINES {
                p.spawn((
                    PanelLine(i),
                    TextSpan::new(""),
                    TextFont { font_size: FontSize::Px(14.0), ..default() },
                    TextColor(PLAIN),
                ));
            }
        });
}

/// Average and worst of `xs`.
fn avg_worst(xs: impl Iterator<Item = f64> + Clone) -> [f64; 2] {
    let n = xs.clone().count().max(1);
    let sum: f64 = xs.clone().sum();
    [sum / f64::from(u32::try_from(n).unwrap_or(u32::MAX)), xs.fold(0.0, kn_math::det::max)]
}

/// What happened, the counts that are not nought.
fn happened(c: &Count) -> String {
    let counts = [
        ("burning", c.burning),
        ("broken", c.broken),
        ("leaking", c.leaking),
        ("runaway", c.runaway),
        ("faded", c.faded),
        ("failing", c.failing),
        ("cracked", c.cracked),
        ("fractured", c.fractured),
        ("crushed", c.crushed),
        ("fuses", c.fuses),
        ("dented", c.dented),
        ("buckled", c.buckled),
        ("fallen", c.fallen),
    ];
    let parts: Vec<String> = counts.iter().filter(|(_, n)| *n > 0).map(|(w, n)| format!("{w} {n}")).collect();
    if parts.is_empty() { "nothing has happened yet".to_owned() } else { parts.join(", ") }
}

/// The scale's budget for the average, ms.
fn allowed(lab: &Lab) -> f64 {
    let b = lab.kind.budget();
    match lab.scale {
        1 => b.average,
        2 => b.scaled[0],
        4 => b.scaled[1],
        _ => b.scaled[2],
    }
}

/// Bench 6's lines.
fn scene_lines(lab: &Lab, scene: &Scene) -> Vec<(String, Color)> {
    let frames = &lab.frames;
    let [damage, worst] = avg_worst(frames.iter().map(|f| f.damage));
    let [physics, _] = avg_worst(frames.iter().map(|f| f.physics));
    let [networks, _] = avg_worst(frames.iter().map(|f| f.networks));
    let budget = lab.kind.budget();
    let (average, most) = (allowed(lab), budget.worst);
    let tone = |pass: bool| if pass { GREEN } else { RED };
    let world = scene.world();
    let mut out = vec![
        (
            format!(
                "{} x{}: {} bodies, {:.0} s ({} frames)\n",
                lab.kind.name(),
                lab.scale,
                world.bodies().count(),
                scene.now().value(),
                frames.len()
            ),
            PLAIN,
        ),
        (format!("damage average {damage:.3} ms (allowed {average})\n"), tone(damage <= average)),
    ];
    // The worst frame's budget is set at x1 only.
    if lab.scale == 1 {
        out.push((format!("damage worst   {worst:.3} ms (allowed {most})\n"), tone(worst <= most)));
    } else {
        out.push((format!("damage worst   {worst:.3} ms\n"), PLAIN));
    }
    out.push((format!("physics {physics:.3} ms, networks {networks:.3} ms\n"), PLAIN));
    out.push((format!("{}\n", happened(&scene.count())), PLAIN));
    if let Some((took, days)) = lab.skipped {
        out.push((format!("skipped {days:.0} days in {took:.1} ms\n"), PLAIN));
    }
    if let Some((kind, scale, [one, ten])) = lab.checked {
        let same = one.is_some() && one == ten;
        let does = if same { "goes the same to the last bit" } else { "goes DIFFERENTLY" };
        let text = format!("{} x{scale}: {does} on 1 thread and on 10\n", kind.name());
        out.push((text, tone(same)));
    }
    out.push(("1-7 benches  Tab scene  [ ] scale  R rebuild  T 30 days  Y year  H check  F3".to_owned(), PLAIN));
    out
}

/// The beams that tip: the push on them and how they stand.
fn tipped(tip: &Tipping) -> (&'static str, Vec<String>) {
    let state = if tip.roll > 0.0 {
        format!("the far one has rolled over by {:.0} degrees", tip.roll.to_degrees())
    } else {
        "both stand".to_owned()
    };
    let lines = vec![
        format!(
            "push {:.1} kN; held sideways it takes {:.0} kN, free {:.1}\n",
            tip.push / 1e3,
            tip.held_takes / 1e3,
            tip.free_takes / 1e3
        ),
        format!("{state}\n"),
    ];
    ("tip: two 6 m IPE 200 beams, the far one held every metre", lines)
}

/// The aluminium tubes: their load and how each takes it.
fn alloyed(tubes: &Tubes) -> (&'static str, Vec<String>) {
    let how = |n: usize| match (tubes.off.get(n), tubes.bent_at.get(n)) {
        (Some(true), _) => "torn off".to_owned(),
        (_, Some(Some(at))) => format!("bending since {:.1} kN", at / 1e3),
        _ => "straight".to_owned(),
    };
    let lines = vec![
        format!("{:.1} kN at each end; 6082-T6 clamped: {}\n", tubes.load / 1e3, how(0)),
        format!("6082-T6 welded: {}; 5083 welded: {}\n", how(1), how(2)),
    ];
    ("alloy: three 80x5 aluminium tubes, a metre out from the wall", lines)
}

/// The car door: its frame's racking, its room in it and what opens it.
fn racked(door: &Hung) -> (&'static str, Vec<String>) {
    let state = match door.pried {
        Some(bar) => format!("jammed, pried out at {:.0} N", bar),
        None if door.room < 0.0 => "jammed".to_owned(),
        None => "swings".to_owned(),
    };
    let lines = vec![
        format!("frame racked {:.0} mm, {:.1} mm of room on its diagonal\n", door.racked * 1e3, door.room * 1e3),
        format!(
            "pinched by {:.2} kN, pulled by {:.0} N, open {:.0} degrees: {state}\n",
            door.pinch / 1e3,
            door.pull,
            door.open.to_degrees()
        ),
        format!(
            "side window: its frame leans {:.1} mrad, {}\n",
            door.window.0 * 1e3,
            if door.window.1 { "whole" } else { "DICED" }
        ),
    ];
    ("door: a car door in a frame racked 5 mm at a time", lines)
}

/// Bench 1's lines.
fn machine_lines(machine: &TestingMachine) -> Vec<(String, Color)> {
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

/// Bench 2's lines.
fn crash_lines(lab: &Lab, rig: &CrashRig) -> Vec<(String, Color)> {
    let into = match rig.against {
        Against::Wall => "a rigid wall",
        Against::Middle => "a post in its middle",
        Against::Rail => "a post before its right rail",
        Against::Corner => "a post outside its right rail",
    };
    let mut out = vec![(format!("Bench 2, crash rig: a 1500 kg car into {into} at {:.0} km/h\n", rig.speed), PLAIN)];
    if let Some(i) = rig.impact() {
        let stop = if i.bottomed { ", to its stop" } else { "" };
        out.push((format!("speed now {:.1} km/h\n", i.speed), PLAIN));
        out.push((format!("front in {:.0} mm{stop}, it took {:.1} kJ\n", i.crushed * 1e3, i.work), PLAIN));
        if i.turned.abs() > 1.0 {
            out.push((format!("turned round the post by {:.0} degrees\n", i.turned), PLAIN));
        }
        let screen = match i.windscreen {
            Pane::Intact => "whole".to_owned(),
            Pane::Diced => "diced".to_owned(),
            Pane::Cracked { density } => format!("cracked over {:.0} %", density * 100.0),
            Pane::Bowed { share } => format!("bowed, {:.0} % of the way through", share * 100.0),
            Pane::Torn { hole } => format!("torn, a {:.0} cm2 breach", hole * 1e4),
        };
        let yes = |b: bool| if b { "yes" } else { "no" };
        out.push((
            format!(
                "radiator holed {}, fuse blown {}, headlamp's lead broken {}\n",
                yes(i.radiator),
                yes(i.fuse),
                yes(!i.lit)
            ),
            PLAIN,
        ));
        out.push((format!("windscreen {screen}; side windows diced {}\n", i.sides), PLAIN));
        out.push((format!("bonnet's deepest dent {:.0} mm\n", i.dent), PLAIN));
    }
    let [frame, _] = avg_worst(lab.frames.iter().map(|f| f.physics));
    out.push((format!("frame {frame:.3} ms\n"), PLAIN));
    out.push(("Tab a crash sled  [ ] speed  P wall or post  R again  1-7 benches  F3 panel".to_owned(), PLAIN));
    out
}

/// The sled's lines.
fn sled_lines(lab: &Lab, sled: &Sled) -> Vec<(String, Color)> {
    let (time, stops, _) = sled.clock();
    let mut out = vec![(
        format!("Bench 2, a crash sled at {:.0} km/h, {:+.2} s from its stop\n", lab.speed, time - stops),
        PLAIN,
    )];
    for (Rider { has: (belt, bag), forward, struck, hic, peak, webbing, bag: (over, spent), folded, reel }, who) in
        sled.riders().zip(["nearer", "farther"])
    {
        let has = match (belt, bag) {
            (true, true) => "belt and airbag",
            (true, false) => "belt alone",
            (false, true) => "airbag alone",
            _ => "neither belt nor airbag",
        };
        let hit = if *struck { ", STRUCK THE DASH" } else { "" };
        let column = match lab.wheel {
            Wheel::None => String::new(),
            Wheel::Folds => format!(", column folded {:.0} mm", 1e3 * folded),
            Wheel::Solid => ", column solid".to_owned(),
        };
        let gas = if *spent { format!(", bag fired, {over:.0} kPa") } else { String::new() };
        let (locked, slipped, fired) = *reel;
        let webbing_reel = match (belt, locked, fired) {
            (true, true, true) => format!(", reel locked and {slipped:.0} mm out, pretensioner fired"),
            (true, true, false) => format!(", reel locked and {slipped:.0} mm out"),
            (true, false, _) => ", reel still free".to_owned(),
            (false, _, _) => String::new(),
        };
        out.push((
            format!(
                "the {who}, {has}: thrown {:.2} m{hit}, {peak:.0} g, HIC {hic:.0} of 700, webbing {webbing:.1} kN{webbing_reel}{gas}{column}\n",
                forward
            ),
            if *hic > 700.0 { RED } else { PLAIN },
        ));
    }
    out.push((
        "Tab what comes after a crash  B belt  G airbag  C steering column  [ ] speed  R again  1-7 benches  F3 panel"
            .to_owned(),
        PLAIN,
    ));
    out
}

/// The wreck's lines.
fn wreck_lines(lab: &Lab, wreck: &Wreck) -> Vec<(String, Color)> {
    let Some(r) = wreck.reading() else { return vec![("the car could not be built\n".to_owned(), PLAIN)] };
    let how = ["gently", "on a motorway", "up a mountain"].get(lab.driven).copied().unwrap_or("");
    let names = ["radiator", "belt", "fuel line", "oil line"];
    let broken: Vec<&str> = names.into_iter().zip(r.broken).filter_map(|(n, b)| b.then_some(n)).collect();
    let hoses = ["fuel", "radiator", "oil"].into_iter().zip(r.hoses);
    let hoses: Vec<&str> = hoses.filter_map(|(n, b)| b.then_some(n)).collect();
    let word = |on: bool| if on { "burning" } else { "not alight" };
    let e = r.engine;
    let state = if e.harm[1] > 0.5 {
        "its pistons seized"
    } else if e.rpm <= 0.0 {
        "stopped"
    } else {
        "running"
    };
    let [diesel, oil] = r.puddles;
    let hurried = if lab.hurry { ", time x8" } else { "" };
    vec![
        (
            format!("Bench 2, after a crash at {:.0} km/h, driven {how} before: {:.0} s{hurried}\n", lab.speed, r.time),
            PLAIN,
        ),
        (
            format!(
                "front folded {:.0} mm; broken: {}\n",
                r.impact.crushed * 1e3,
                if broken.is_empty() { "nothing".to_owned() } else { broken.join(", ") }
            ),
            PLAIN,
        ),
        (
            format!(
                "engine {state}, {:.0} rpm, key {}; water {:.0} C, {:.1} L left; metal {:.0} C; oil {:.1} L, {:.1} bar\n",
                e.rpm,
                if e.key { "on" } else { "off" },
                e.celsius[0],
                e.coolant.0,
                e.celsius[1],
                e.oil.1,
                e.oil.0
            ),
            PLAIN,
        ),
        (format!("turbine housing {:.0} C (dripping oil lights at 510, diesel at 543)\n", r.housing), PLAIN),
        (format!("diesel {:.1} m2 {}, {:.0} g/s runs in\n", diesel.0, word(diesel.2), diesel.1), PLAIN),
        (format!("oil {:.1} m2 {}, {:.0} g/s\n", oil.0, word(oil.2), oil.1), PLAIN),
        (
            format!("{} tyres burning, front {}; all of it gives {:.2} MW\n", r.burning.0, word(r.burning.1), r.heat),
            PLAIN,
        ),
        (
            format!(
                "bottom hose {}, hoses burnt through: {}{}\n",
                match r.pinched {
                    (_, true) => "cut".to_owned(),
                    (open, _) if open < 1.0 => format!("squashed to {:.0} % of its bore", 100.0 * open),
                    _ => "whole".to_owned(),
                },
                if hoses.is_empty() { "none".to_owned() } else { hoses.join(", ") },
                if wreck.loose { "; the turbo's oil line is loose" } else { "" }
            ),
            PLAIN,
        ),
        ("Tab crash rig  [ ] speed  L how driven  O loosen the turbo's oil line  Q key  F foam  T time x8  R again  1-7 benches".to_owned(), PLAIN),
    ]
}

/// Bench 3's lines.
fn fatigue_lines(rig: &FatigueRig) -> Vec<(String, Color)> {
    let r = rig.reading();
    let crack = match r.stage {
        Stage::Initiating { remaining } => format!("no crack to see, {:.0} % of its life left", remaining * 100.0),
        Stage::Growing { ratio } => format!("a crack {:.0} % of the way to breaking", ratio * 100.0),
        Stage::Fractured => "broken through".to_owned(),
    };
    let [painted, chipped, galvanised] = r.loss;
    vec![
        ("Bench 3, fatigue rig: a boom's weld toe at 100x its duty, plates on the coast (C5)\n".to_owned(), PLAIN),
        (format!("{} cycles live, {:.1} years skipped\n", r.cycles, r.years), PLAIN),
        (format!("weld toe's Miner sum {:.4}: {crack}\n", r.damage), PLAIN),
        if r.off {
            ("the boom has broken off at its weld\n".to_owned(), RED)
        } else {
            (format!("its end hangs {:.1} mm under its load\n", r.droop), PLAIN)
        },
        (
            format!("steel lost: painted {painted:.0} um, chipped {chipped:.0} um, galvanised {galvanised:.0} um\n"),
            PLAIN,
        ),
        (format!("galvanised plate's zinc left {:.0} um of 85\n", r.zinc), PLAIN),
        ("O a lift three times as heavy  T skip a year  N a month  R again  1-7 benches  F3 panel".to_owned(), PLAIN),
    ]
}

/// Bench 4's lines.
fn workshop_lines(bay: &Workshop) -> Vec<(String, Color)> {
    let hours = bay.run / 3600.0;
    let (title, lines): (&str, Vec<String>) = match bay.instruments() {
        Instruments::Brakes { disc, friction, worn, wet, kind, iron, spent } => (
            "brake dyno at 10x: a pad holding 7.4 kW on its disc",
            vec![
                format!(
                    "disc {disc:.0} C, {kind} pad friction {friction:.2}, lining worn {worn:.2} of 10 mm, {:.0} % wet\n",
                    wet * 100.0
                ),
                format!(
                    "disc {:.2} mm thick (20 at the least){}{}, warped {:.0} um, rust {:.0} um\n",
                    iron[0],
                    if spent[1] { ", too thin" } else { "" },
                    if spent[0] { ", cracked" } else { "" },
                    iron[1],
                    iron[2]
                ),
                "B dunks it  P other pads  N a night in the rain\n".to_owned(),
                format!("run {:.0} s\n", bay.run),
            ],
        ),
        Instruments::Drums(r) => {
            let [disc, apart, linked] = r.lines.map(|p| p / 1e5);
            (
                "three brakes at 10x, each holding a car down a hill",
                vec![
                    format!("iron {:.0} C, linings' friction {:.2}, {:.0} % wet\n", r.hot, r.friction, r.wet * 100.0),
                    format!("line at the disc {disc:.0} bar, drum {apart:.0} bar, duo-servo drum {linked:.0} bar\n"),
                    format!("hot drums' pistons go {:.1} mm farther; B dunks them\n", r.longer * 1e3),
                ],
            )
        }
        Instruments::Filter { drop, bypassed, dirt, life } => (
            "filter feeding a 6208 bearing, 10 min a frame",
            vec![
                format!("drop {drop:.2} bar, {dirt:.0} g held, {:.0} % of the flow round it\n", bypassed * 100.0),
                format!("bearing life {:.0} h now, {:.0} h on clean oil ({hours:.0} h run)\n", life[0], life[1]),
            ],
        ),
        Instruments::Hose { age, burst, leak } => (
            "a 275 bar hose in 120 C oil, 10 h a frame",
            vec![
                format!("elastomer aged {:.0} %, bursts at {burst:.0} bar\n", age * 100.0),
                format!("leak {leak:.3} mm2 ({hours:.0} h run)\n"),
            ],
        ),
        Instruments::Loom(r) => ("a 12 V blower on 4 m of 1 mm2 wire at 5x", loom_lines(&r)),
        Instruments::Winding { consumed, resistance, leakage, broken } => {
            let state = if broken { "broken down" } else { "sound" };
            (
                "a class F winding at a 175 C hot spot, 10 h a frame",
                vec![
                    format!("1 kV tester: {resistance:.1} Mohm, {leakage:.1} uA; {state}\n"),
                    format!("life used {:.0} % ({hours:.0} h run)\n", consumed * 100.0),
                ],
            )
        }
    };
    let mut out = vec![(format!("Bench 4, workshop bay; {title}\n"), PLAIN)];
    out.extend(lines.into_iter().map(|l| (l, PLAIN)));
    if bay.turns().is_some() && bay.stand != Stand::Loom {
        out.push(("drawn large, and turning a tenth as fast as it does\n".to_owned(), PLAIN));
    }
    out.push(("Tab stand  Q quick service  R new parts  1-7 benches  F3 panel".to_owned(), PLAIN));
    out
}

/// The loom's lines.
fn loom_lines(r: &LoomReading) -> Vec<String> {
    let fuse = match (r.fitted, r.blown) {
        (Fitted::Nail, _) => "a nail where its 10 A fuse was",
        (Fitted::Right, false) => "its 10 A fuse",
        (Fitted::Right, true) => "its 10 A fuse, blown",
        (Fitted::Big, false) => "a 30 A fuse where a 10 A one belongs",
        (Fitted::Big, true) => "a 30 A fuse, blown",
    };
    let state = match (r.parted, r.shorted, r.smokes) {
        (true, ..) => "melted through",
        (_, true, [_, true]) => "on its return wire, the loom burning",
        (_, true, _) => "through its insulation, on its return wire",
        (_, _, [true, _]) => "smoking",
        _ => "sound",
    };
    let wheel = if r.jammed { ", a rag in its wheel" } else { "" };
    vec![
        format!("{fuse}: {:.0} A from the battery\n", r.amps[0]),
        format!("blower {:.0} rpm on {:.1} A{wheel}\n", r.rpm, r.amps[1]),
        format!("wire {:.0} C, {state}, {:.0} % of its insulation left\n", r.wire.0, r.wire.1 * 100.0),
        format!("B a rag in the blower  P the next fuse and a new loom ({:.0} s)\n", r.time),
    ]
}

/// Bench 5's lines.
fn fire_lines(lab: &Lab, bay: &FireBay) -> Vec<(String, Color)> {
    let r = bay.reading();
    let [frame, worst] = avg_worst(lab.frames.iter().map(|f| f.physics));
    let fighting = match bay.fighting {
        Fighting::None => "not fought",
        Fighting::Powder => "powder on it",
        Fighting::Carbon => "room flooded with CO2",
        Fighting::Foam => "foam over the pool",
    };
    let of = if bay.made == Made::Steel { "steel" } else { "aluminium" };
    let fire = if r.burning { format!("burning, {:.2} MW", r.heat) } else { "out".to_owned() };
    vec![
        (format!("Bench 5, fire bay: 1 m2 diesel pool under a loaded portal of {of}, 120 m3 room\n"), PLAIN),
        (format!("fire {fire}, {fighting}; oxygen {:.1} %\n", r.oxygen * 100.0), PLAIN),
        (format!("hottest {of} holding {:.0} C, keeps {:.0} % of its yield\n", r.steel, r.strength * 100.0), PLAIN),
        (format!("welds broken {}, block dropped {:.0} mm, hose split {}\n", r.broken, r.sag, r.leaking), PLAIN),
        {
            let (ppm, taken, warned, muddled, under) = r.fighter;
            let air = if under > 0.0 {
                format!("{under:.0} s of air past bearing")
            } else if muddled {
                "muddled".to_owned()
            } else if warned {
                "warned to get out".to_owned()
            } else {
                "bearable".to_owned()
            };
            (format!("the air in there: {ppm:.0} ppm CO, {taken:.1} % of a fighter's blood, {air}\n"), PLAIN)
        },
        (
            format!(
                "{:.1} kg of powder left, gauge {:.0} bar; frame {frame:.3} ms, worst {worst:.3} ms\n",
                r.powder.0, r.powder.1
            ),
            PLAIN,
        ),
        watch_line(r.watched, bay.held()),
        ("Tab yard  L light  P powder (hold)  C CO2  F foam  J a truck's dust  H hold the panel  G steel or aluminium frame  R rebuild  1-7 benches  F3 panel".to_owned(), PLAIN),
    ]
}

/// What the fire bay's detectors and their panel say.
fn watch_line(w: Watched, held: bool) -> (String, Color) {
    let names = ["smoke", "heat", "flame eye", "cable"];
    let on: Vec<&str> = names.into_iter().zip(w.calls).filter(|(_, c)| *c).map(|(n, _)| n).collect();
    let calls = if on.is_empty() { "nothing calls".to_owned() } else { format!("{} call", on.join(", ")) };
    let panel = match w.called {
        Called::Quiet => "quiet".to_owned(),
        Called::Alarm => "ALARM".to_owned(),
        Called::Leave(s) => format!("LEAVE, CO2 in {s:.0} s{}", if held { ", held" } else { "" }),
        Called::Released => "CO2 let go".to_owned(),
    };
    let line =
        format!("panel {panel}: {calls}; smoke head {:.0} % there, heat head {:.0} C\n", 100.0 * w.smoke, w.warm);
    (line, if w.called == Called::Quiet { PLAIN } else { RED })
}

/// The fire yard's lines.
fn yard_lines(lab: &Lab, yard: &FireYard) -> Vec<(String, Color)> {
    let r = yard.reading();
    let [frame, worst] = avg_worst(lab.frames.iter().map(|f| f.damage));
    let word = |on: bool| if on { "burning" } else { "not alight" };
    let (cells, hottest, own) = r.pack;
    vec![
        (
            format!("Bench 5, fire yard: a lorry over a cut {} line, {:.0} s, wind {:+.0} m/s\n",
                if yard.petrol { "petrol" } else { "diesel" },
                r.time,
                r.wind),
            PLAIN,
        ),
        (
            format!(
                "leak {}, puddle {:.1} m2 {}{}; all of it gives {:.2} MW\n",
                if yard.leaking { "runs" } else { "stopped" },
                r.puddle.0,
                word(r.puddle.1),
                match (yard.foamed, yard.played) {
                    (true, _) => " under foam",
                    (_, Played::Jet) => ", a jet on it",
                    (_, Played::Fog) => ", a fog on it",
                    _ => "",
                },
                r.heat
            ),
            PLAIN,
        ),
        (
            format!(
                "tyres {} burst, {} burning, {} burnt out, cords at {:.0} C in the hottest whole one; tank {}, {:.0} kg of fuel in it\n",
                r.burst.0,
                r.tyres.0,
                r.tyres.1,
                r.burst.1,
                word(r.tank.0),
                r.tank.1
            ),
            PLAIN,
        ),
        (
            format!(
                "car's pack: {cells} of 96 cells gone, hottest {hottest:.0} C, its flame {own:.2} MW, {:.0} g of HF\n",
                r.fluoride
            ),
            PLAIN,
        ),
        (format!("a person 4 m upwind takes {:.1} kW/m2 (2.5 is pain, 10 burns in seconds)\n", r.person), PLAIN),
        (format!("frame {frame:.3} ms, worst {worst:.3} ms\n"), PLAIN),
        ("Tab bay  L light  [ ] wind  Q leak  P petrol or diesel  C chafe a battery lead  W water, jet or fog  F foam  R rebuild  1-7 benches  F3 panel".to_owned(), PLAIN),
    ]
}

/// Bench 7's lines.
fn worn_lines(yard: &WornYard) -> Vec<(String, Color)> {
    let r = yard.reading();
    let wheel = |(speed, spent, seized): (f64, f64, bool)| {
        let state =
            if seized { "seized".to_owned() } else { format!("{:.1} % of its life left", (1.0 - spent) * 100.0) };
        format!("{speed:.0} rpm, {state}")
    };
    let bar = |(side, used, broken): (f64, f64, bool)| {
        if broken { "broken".to_owned() } else { format!("{side:.2} mm, {:.0} % of its strength in use", used * 100.0) }
    };
    let [rams, wheels, bars] =
        [r.rams.map(|(out, bar)| format!("{out:.0} mm out at {bar:.1} bar")), r.wheels.map(wheel), r.bars.map(bar)];
    let jacks = r.jacks.map(|(out, folded)| format!("{out:.0} mm out{}", if folded { ", its rod folded" } else { "" }));
    let mut out =
        vec![("Bench 7, the worn yard: of each pair the left one is sound, the right one worn\n".to_owned(), PLAIN)];
    for (what, [sound, worn]) in [("rams", rams), ("flywheels", wheels), ("bars", bars), ("jacks", jacks)] {
        out.push((format!("{what}: {sound}\n"), PLAIN));
        out.push((format!("   worn: {worn}\n"), PLAIN));
    }
    out.push((format!("{} years on the coast\n", r.years), PLAIN));
    out.push(("T skip a year  Q new parts  Tab the crane  R again  1-7 benches  F3 panel".to_owned(), PLAIN));
    out
}

/// The panel's lines.
fn lines(lab: &Lab) -> Vec<(String, Color)> {
    match &lab.rig {
        Rig::Machine(machine) => machine_lines(machine),
        Rig::Crash(rig) => crash_lines(lab, rig),
        Rig::Wreck(wreck) => wreck_lines(lab, wreck),
        Rig::Sled(sled) => sled_lines(lab, sled),
        Rig::Fatigue(rig) => fatigue_lines(rig),
        Rig::Workshop(bay) => workshop_lines(bay),
        Rig::Fire(bay) => fire_lines(lab, bay),
        Rig::Yard(yard) => yard_lines(lab, yard),
        Rig::Meadow(meadow) => {
            let bad = |(line, bad)| (line, if bad { RED } else { PLAIN });
            meadow::lines(meadow).into_iter().map(bad).collect()
        }
        Rig::Scene(scene) => scene_lines(lab, scene),
        Rig::Worn(yard) => worn_lines(yard),
        Rig::Crane(crane) => {
            let bad = |(line, bad)| (line + "\n", if bad { RED } else { PLAIN });
            crane::lines(crane).into_iter().map(bad).collect()
        }
        Rig::Truck(truck) => {
            let bad = |(line, bad)| (line + "\n", if bad { RED } else { PLAIN });
            forklift::lines(truck, lab.freight).into_iter().map(bad).collect()
        }
        Rig::Reach(machine) => {
            let bad = |(line, bad)| (line + "\n", if bad { RED } else { PLAIN });
            telehandler::lines(machine, lab.site).into_iter().map(bad).collect()
        }
        Rig::Barrel(tank) => {
            let bad = |(line, bad)| (line + "\n", if bad { RED } else { PLAIN });
            barrel::lines(tank).into_iter().map(bad).collect()
        }
        Rig::Pole(crash) => {
            let bad = |(line, bad)| (line + "\n", if bad { RED } else { PLAIN });
            pole::lines(crash).into_iter().map(bad).collect()
        }
        Rig::Hose(hose) => {
            let bad = |(line, bad)| (line + "\n", if bad { RED } else { PLAIN });
            whip::lines(hose).into_iter().map(bad).collect()
        }
        Rig::Shutter(door) => {
            let bad = |(line, bad)| (line + "\n", if bad { RED } else { PLAIN });
            shutter::lines(door, lab.note).into_iter().map(bad).collect()
        }
    }
}

/// Rewrites the panel from the last frames; F3 shows and hides it.
pub(crate) fn refresh(
    keys: Res<ButtonInput<KeyCode>>,
    lab: Res<Lab>,
    mut panel: Query<&mut Visibility, With<Panel>>,
    mut spans: Query<(&PanelLine, &mut TextSpan, &mut TextColor)>,
) {
    if keys.just_pressed(KeyCode::F3) {
        for mut v in &mut panel {
            *v = if *v == Visibility::Hidden { Visibility::Inherited } else { Visibility::Hidden };
        }
    }
    let mut out = lines(&lab);
    // Under what the bench says, or on its last line where it fills the panel.
    let lens = format!("\n{}", lab.lens.called());
    if out.len() < LINES {
        out.push((lens, PLAIN));
    } else if let Some((last, _)) = out.last_mut() {
        last.push_str(&lens);
    }
    for (line, mut span, mut colour) in &mut spans {
        let (text, c) = out.get(line.0).cloned().unwrap_or_default();
        span.0 = kn_shell::text::ascii(&text);
        colour.0 = c;
    }
}
