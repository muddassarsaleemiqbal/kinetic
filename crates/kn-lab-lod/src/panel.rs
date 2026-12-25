//! The panel (F3): the bench, the frame's time and the reducing and waking in it over the last frames against its
//! scene's budget, what is reduced and what woke it, and the keys.

use bevy::prelude::*;
use bevy::text::FontSize;
use kn_stress::lod::monster::{Phase, RoadTrain, TrainReading};
use kn_stress::lod::{CarState, EverythingReading, FarAndBack, GridTown, LivingTown, PostKind, TownReading, Yard};

use crate::benches::{LodBench, Shown};
use crate::look::Tint;
use crate::sim::{Frame, Lab};

/// Lines the panel holds.
const LINES: usize = 14;
const GREEN: Color = Color::srgb(0.45, 0.95, 0.45);
const RED: Color = Color::srgb(1.0, 0.4, 0.35);
const PLAIN: Color = Color::srgb(0.95, 0.95, 0.9);
const KEYS: &str = "1 to 7 bench  [ ] scale  F line to earth  Shift+F all phases  P player  N hurry (hold)  V colours  H hashes  R rebuild  \
                    Space hold  F3";

/// The panel.
#[derive(Component)]
pub(crate) struct Panel;

/// One of its lines.
#[derive(Component)]
pub(crate) struct PanelLine(usize);

pub(crate) fn spawn(mut commands: Commands) {
    let font = || TextFont { font_size: FontSize::Px(14.0), ..default() };
    commands
        .spawn((
            Panel,
            Text::new(""),
            font(),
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
                p.spawn((PanelLine(i), TextSpan::new(""), font(), TextColor(PLAIN)));
            }
        });
}

/// Average and worst of `xs`.
fn avg_worst(xs: impl Iterator<Item = f64> + Clone) -> (f64, f64) {
    let n = u32::try_from(xs.clone().count()).unwrap_or(u32::MAX).max(1);
    (xs.clone().sum::<f64>() / f64::from(n), xs.fold(0.0, kn_math::det::max))
}

/// The frames' times against the scene's budget, green within it and red past it.
fn times(frames: &[Frame], bench: LodBench) -> Vec<(String, Color)> {
    if frames.is_empty() {
        return vec![("no frames timed yet".to_owned(), PLAIN)];
    }
    let (total, lod) = (avg_worst(frames.iter().map(|f| f.total)), avg_worst(frames.iter().map(|f| f.lod)));
    let (budget, most) = bench.budget();
    let pass = |ok: bool| if ok { GREEN } else { RED };
    vec![
        (format!("frame {:.2} ms of {most:.1}, worst {:.2}", total.0, total.1), pass(total.0 <= most)),
        (format!("reducing and waking {:.3} ms of {:.2}", lod.0, budget.lod), pass(lod.0 <= budget.lod)),
    ]
}

/// What is reduced and what has happened.
fn town(town: &GridTown, r: TownReading) -> Vec<String> {
    let (nodes, eliminated) = town.size();
    let streets = town.streets();
    let dead = streets.iter().filter(|s| !s.live).count();
    let mut rates = [0_usize; 3];
    for post in town.posts() {
        if let PostKind::Car { every, .. } = post.kind
            && let Some(n) = rates.get_mut(if every <= 1 { 0 } else { usize::from(every > 4) + 1 })
        {
            *n += 1;
        }
    }
    let [near, mid, far] = rates;
    let (failed, unsettled, off) = town.faults();
    vec![
        format!("{} of {} streets reduced, up to {eliminated} of {nodes} nodes", r.reduced, streets.len()),
        format!("{} lines down, {} of them woke a street, {} trips, {dead} streets dead", r.strikes, r.woken, r.trips),
        format!("{} cars charging; stepped at 240 Hz {near}, 60 Hz {mid}, 10 Hz {far}", r.charging),
        format!("{} gensets on the grid, giving {:.0} kW", r.joined, r.output * 1e-3),
        format!("solves failed {failed}, unsettled {unsettled}, off by {off:.1e}"),
    ]
}

/// Where a visit to the train stands.
fn visit(phase: Phase) -> &'static str {
    match phase {
        Phase::Coming => "flying in",
        Phase::Aboard(_) => "aboard",
        Phase::Leaving => "flying off",
    }
}

/// What the train is now, what it holds and what has happened to it.
fn train(train: &RoadTrain, r: TrainReading) -> Vec<String> {
    let (failed, unsettled) = train.faults();
    let wrong = train.wrong().unwrap_or("nothing");
    let holds = if r.tier < 3 {
        format!("batteries {:.0} kC, {} fuses blown", r.charge * 1e-3, r.blown)
    } else {
        format!("on its road alone, {:.1} MB kept of it", f64::from(u32::try_from(r.kept).unwrap_or(u32::MAX)) * 1e-6)
    };
    vec![
        format!("LOD{}; the player {}, {:.0} m from its cab; visits made {}", r.tier, visit(r.phase), r.gap, r.visits),
        format!("{:.2} km along at {:.1} m/s, {:.0} kg of fuel", r.at * 1e-3, r.speed, r.fuel),
        holds,
        format!(
            "worst weld {:.3} of its strength, {} broken, {} pieces by it, {} left behind",
            r.worst, r.broken, r.pieces.0, r.pieces.1
        ),
        format!(
            "tiers changed {} finer, {} coarser; slowest build {:.2} s of 2",
            r.changes.0,
            r.changes.1,
            train.slowest()
        ),
        format!("solves failed {failed}, unsettled {unsettled}; went wrong: {wrong}"),
    ]
}

/// What the site's manager asks for, what stands locked, and what the foreman's gauge reads.
fn site(yard: &Yard) -> Vec<String> {
    let r = yard.reading();
    let [full, reduced, lumped, abroad, _] = r.held;
    let (faults, failed, unsettled) = yard.faults();
    let bus = yard.sets().reading();
    let gauge = r.gauge.map_or("on nothing".to_owned(), |(k, reads)| {
        if reads > 1e3 {
            format!("on crane {}: {:.0} bar", k + 1, reads * 1e-5)
        } else {
            format!("on a set: {reads:.2} Hz")
        }
    });
    let names = [
        "the player aboard",
        "a gauge",
        "the flow view",
        "a camera",
        "the foreman's reach",
        "a near contact",
        "a fault",
        "a coupling",
    ];
    let why: Vec<String> =
        r.pins.iter().zip(names).filter(|(n, _)| **n > 0).map(|(n, why)| format!("{n} by {why}")).collect();
    let why = if why.is_empty() { "none".to_owned() } else { why.join(", ") };
    vec![
        format!("machines held at LOD0 {full}, LOD1 {reduced}, LOD2 {lumped}, LOD3 {abroad}; {} changes", r.changes),
        format!("{} of the cranes' {} joints locked", r.locked.0, r.locked.1),
        format!(
            "held whole: {why}; C {} a camera where you look, G turns the flow view {} there",
            if yard.filmed() { "takes away" } else { "sets down" },
            if yard.flows() { "off" } else { "on" }
        ),
        format!("the foreman's gauge is {gauge}; {} put on so far", r.attached),
        format!("the cranes' boom feet: the most tired weld has had {:.2e} of its life", r.worn),
        format!("five sets in parallel at {:.2} Hz", bus.hertz),
        format!("{:.0} s; faults {faults}; solves failed {failed}, unsettled {unsettled}", yard.time()),
    ]
}

/// The town of cars.
fn living(town: &LivingTown) -> Vec<String> {
    let (r, (cars, beyond), (_, room)) = (town.reading(), town.size(), town.books());
    let [a, b, c, d] = r.tiers;
    let ([nearer, mid, far], [off, less, gone]) = (r.finer, r.coarser);
    vec![
        format!("{cars} cars in the town: LOD0 {a}, LOD1 {b}, LOD2 {c}, LOD3 {d}; {beyond} beyond it"),
        format!("came nearer across LOD0/1, 1/2, 2/3: {nearer}, {mid}, {far}; went farther: {off}, {less}, {gone}"),
        format!(
            "{} work units held; least room between two cars {room:.1} m; a west wind of {:.0} m/s (G)",
            r.cost,
            town.wind().0
        ),
        format!(
            "a change moved a car {:.1e} m, {:.1e} m/s at most; {} failed",
            r.jump.place,
            r.jump.speed,
            town.faults()
        ),
    ]
}

/// L5's train, stream, site and budget.
fn everything(r: &EverythingReading) -> Vec<String> {
    let ([train, stream, site, town, all], (came, went)) = (r.work, r.stream);
    vec![
        format!("train LOD{}; the player {}, {:.0} m from its cab", r.train.tier, visit(r.train.phase), r.train.gap),
        format!("work units: train {train}, stream {stream}, site {site}, town {town}, of {all}"),
        format!("{came} cars came, {went} went; the site's machines at LOD0 to LOD4: {:?}", r.site),
    ]
}

/// The two cars: what the whole one has, and by how much the other is off.
fn cars(two: &FarAndBack) -> Vec<String> {
    let Some([a, b]) = two.cars() else { return vec!["the cars are gone".to_owned()] };
    let ([finer, coarser], failed) = two.changes();
    let by = |of: fn(&CarState) -> f64| of(&b) - of(&a);
    let ride = match (a.ride, b.ride) {
        (Some(a), Some(b)) => format!("rides {:+.2} mm, off by {:+.3}", a * 1e3, (b - a) * 1e3),
        _ => "no springs far away".to_owned(),
    };
    vec![
        format!("LOD{} beside LOD{}; the player {:.0} m off", b.tier, a.tier, two.player().0),
        format!("run {:.1} m, off by {:+.3}; {:.2} m/s, by {:+.4}", a.run, by(|c| c.run), a.speed, by(|c| c.speed)),
        format!("energy of motion {:.1} kJ, off by {:+.3}", a.energy * 1e-3, by(|c| c.energy) * 1e-3),
        format!("fuel {:.4} kg, off by {:+.2} g", a.fuel, by(|c| c.fuel) * 1e3),
        format!("battery {:.2} kC, off by {:+.1} C", a.charge * 1e-3, by(|c| c.charge)),
        format!("coolant {:.1} C, off by {:+.2}; {ride}", a.coolant - 273.15, by(|c| c.coolant)),
        format!("tier changed {finer} finer, {coarser} coarser; {failed} failed"),
    ]
}

/// The hash check's line.
fn hashes(checked: Option<[Option<u64>; 2]>) -> (String, Color) {
    match checked {
        Some([Some(one), Some(ten)]) if one == ten => (format!("1 and 10 threads agree: {one:016x}"), GREEN),
        Some(h) => (format!("1 and 10 threads differ: {h:016x?}"), RED),
        None => ("H checks 1 thread against 10".to_owned(), PLAIN),
    }
}

/// Every line of the panel.
fn lines(lab: &mut Lab, tint: Tint) -> Vec<(String, Color)> {
    let mut out = vec![(format!("bench {}, {}", lab.bench.number(), lab.bench.name()), PLAIN)];
    out.extend(times(&lab.frames, lab.bench));
    match &mut lab.shown {
        Some(Shown::Town(t)) => {
            let reading = t.reading();
            out.extend(town(t, reading).into_iter().map(|l| (l, PLAIN)));
        }
        Some(Shown::Site(yard)) => out.extend(site(yard).into_iter().map(|l| (l, PLAIN))),
        Some(Shown::Train(t)) => out.extend(train(t, t.reading()).into_iter().map(|l| (l, PLAIN))),
        Some(Shown::Living(t)) => out.extend(living(t).into_iter().map(|l| (l, PLAIN))),
        Some(Shown::Everything(all)) => {
            let found = living(all.town()).into_iter().chain(everything(&all.reading()));
            out.extend(found.map(|l| (l, PLAIN)));
        }
        Some(Shown::Cars(two)) => out.extend(cars(two).into_iter().map(|l| (l, PLAIN))),
        None => out.push(("the bench could not be built".to_owned(), RED)),
    }
    let at_train = !lab.at_town();
    let on_site = lab.site().is_some();
    let camera = match (at_train, lab.rides) {
        (_, true) if on_site => "the camera goes with the foreman",
        (_, false) if on_site => "the camera is its own (the foreman is the amber post)",
        _ if lab.cars().is_some() && lab.rides => "the player flies off and back by themselves (the amber post)",
        _ if matches!(lab.bench, LodBench::Everything(_)) => {
            "the player goes to the train by themselves (the white post)"
        }
        _ if matches!(lab.bench, LodBench::Living(_)) && lab.rides => {
            "the player drives round the middle (the white post)"
        }
        _ if lab.cars().is_some() => "the player is the camera: fly it away and back",
        (false, true) => "the player drives through the town (the amber post)",
        (false, false) => "the player is the camera",
        (true, true) => "the camera goes with the player",
        (true, false) => "the camera is left where it was (the player is the amber post)",
    };
    out.push((camera.to_owned(), PLAIN));
    out.push((format!("coloured by {}", tint.name(lab.shown.as_ref())), PLAIN));
    out.push(hashes(lab.hashes));
    out.push((KEYS.to_owned(), PLAIN));
    out
}

/// Rewrites the panel; F3 shows and hides it.
pub(crate) fn refresh(
    keys: Res<ButtonInput<KeyCode>>,
    mut lab: ResMut<Lab>,
    tint: Res<Tint>,
    mut panel: Query<&mut Visibility, With<Panel>>,
    mut spans: Query<(&PanelLine, &mut TextSpan, &mut TextColor)>,
) {
    if keys.just_pressed(KeyCode::F3) {
        for mut v in &mut panel {
            *v = if *v == Visibility::Hidden { Visibility::Inherited } else { Visibility::Hidden };
        }
    }
    let out = lines(&mut lab, *tint);
    for (line, mut span, mut colour) in &mut spans {
        let (text, c) = out.get(line.0).cloned().unwrap_or((String::new(), PLAIN));
        span.0 = format!("{}\n", kn_shell::text::ascii(&text));
        colour.0 = c;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The panel's lines fit it, say what is reduced, and turn red past the budget.
    #[test]
    fn the_panel_says_what_is_reduced_and_what_it_costs() {
        let mut lab = Lab::new();
        lab.frames = vec![Frame { lod: 0.01, total: 1.0 }; 10];
        let out = lines(&mut lab, Tint::Tier);
        assert!(out.len() <= LINES, "{} lines", out.len());
        assert_eq!(out[1], ("frame 1.00 ms of 2.8, worst 1.00".to_owned(), GREEN));
        assert!(out[3].0.starts_with("8 of 8 streets reduced"), "{}", out[3].0);
        lab.frames = vec![Frame { lod: 0.5, total: 9.0 }; 10];
        assert!(lines(&mut lab, Tint::Tier)[1..3].iter().all(|(_, c)| *c == RED));
    }

    /// The cars of benches 1 and 6 go through four tiers, and the panel names a colour for each: it named the two of a grid's
    /// streets.
    #[test]
    fn the_panel_names_every_colour_a_car_has() {
        for bench in [LodBench::Twin, LodBench::Living(1)] {
            let mut lab = Lab::new();
            (lab.bench, lab.shown) = (bench, bench.build());
            for (tint, colours) in
                [(Tint::Tier, ["green", "cyan", "amber", "blue"]), (Tint::Cadence, ["green", "cyan", "amber", "grey"])]
            {
                let said =
                    lines(&mut lab, tint).into_iter().map(|l| l.0).find(|l| l.starts_with("coloured by")).unwrap();
                assert!(colours.iter().all(|c| said.contains(c)), "{bench:?}: {said}");
            }
        }
    }

    /// The site's panel fits too, and counts its machines.
    #[test]
    fn the_panel_says_what_the_site_does() {
        let mut lab = Lab::new();
        (lab.bench, lab.shown) = (LodBench::Site(1), LodBench::Site(1).build());
        let out = lines(&mut lab, Tint::State);
        assert!(out.len() <= LINES, "{} lines", out.len());
        assert_eq!(out[0].0, "bench 4, L3, fifty working machines, ×1");
    }

    /// The two cars' panel fits, and says what each is.
    #[test]
    fn the_panel_says_what_the_two_cars_are() {
        let mut lab = Lab::new();
        (lab.bench, lab.shown) = (LodBench::Twin, LodBench::Twin.build());
        let out = lines(&mut lab, Tint::Tier);
        assert!(out.len() <= LINES, "{} lines", out.len());
        assert!(out[2].0.starts_with("LOD3 beside LOD3; the player 0 m off"), "{}", out[2].0);
    }

    /// The train's panel fits too, and says where its visit stands.
    #[test]
    fn the_panel_says_how_far_the_train_is_and_at_what_tier() {
        let mut lab = Lab::new();
        (lab.bench, lab.shown) = (LodBench::Train(1), LodBench::Train(1).build());
        let out = lines(&mut lab, Tint::Tier);
        assert!(out.len() <= LINES, "{} lines", out.len());
        assert!(out[2].0.starts_with("LOD3; the player flying in, 4000 m from its cab"), "{}", out[2].0);
    }
}
