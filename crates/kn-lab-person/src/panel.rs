//! The panel (F3): the bench and what it shows; on bench 6 the person's average and worst frame over the last 120
//! frames against the scene's budget (`person.md` §5.2), green within it and red past it, the parts (controllers,
//! the bodies' step, the crowd), what has happened, and the last determinism check; the keys.

use bevy::prelude::*;
use bevy::text::FontSize;
use kn_person::balance::fall::State;
use kn_stress::person::{
    Athletes, Catch, Clamping, Cover, Filling, Guarded, OnSlope, PersonBench, Reached, Shocked, Site, Task, Tools,
};

use crate::sim::{Lab, LabRes, Overlay, WINDOW};

#[cfg(test)]
mod tests;

/// Lines the panel holds.
pub(crate) const LINES: usize = 16;

/// A line's tone.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum Tone {
    /// Plain.
    #[default]
    Plain,
    /// Within its budget.
    Good,
    /// Past it.
    Bad,
}

impl Tone {
    fn colour(self) -> Color {
        match self {
            Self::Plain => Color::srgb(0.95, 0.95, 0.9),
            Self::Good => Color::srgb(0.45, 0.95, 0.45),
            Self::Bad => Color::srgb(1.0, 0.4, 0.35),
        }
    }
}

/// The panel.
#[derive(Component)]
pub(crate) struct Panel;

/// One of its lines.
#[derive(Component)]
pub(crate) struct PanelLine(usize);

/// Average and worst of `xs`.
fn avg_worst(xs: impl Iterator<Item = f64> + Clone) -> [f64; 2] {
    let n = xs.clone().count().max(1);
    let sum: f64 = xs.clone().sum();
    [sum / f64::from(u32::try_from(n).unwrap_or(u32::MAX)), xs.fold(0.0, kn_math::det::max)]
}

/// The people's state: workers walking and down, riders up, drivers seated, climbers' rungs.
fn people(site: &Site) -> String {
    let t = site.tally();
    let mut parts = vec![format!("{} full bodies, {} laps, {} falls", t.full, t.laps, t.falls)];
    if t.seated > 0 {
        parts.push(format!("{} seated operators", t.seated));
    }
    for w in site.walkers().filter(|w| w.pinned) {
        let (load, left) = (w.person.pinned_by().value(), 100.0 * w.person.airway().breath());
        let out = if w.person.is_out() { ", out" } else { "" };
        parts.push(format!("one pinned: {load:.0} N on the chest leaves {left:.0} % of a breath{out}"));
    }
    for (gone, water, stopped) in site.walkers().filter_map(kn_stress::person::Walker::breath) {
        let heart = if stopped { ", the heart stopped" } else { "" };
        // The breath breaks at 1; what counts from there is the oxygen left in the body.
        let breath = if gone < 1.0 || water == 0.0 {
            format!("{:.0} % of a held breath gone", 1e2 * gone)
        } else {
            "breathing water".to_owned()
        };
        parts.push(format!("one without air: {breath}, lungs {:.0} % full{heart}", 1e2 * water));
    }
    for d in site.drivers() {
        let hands = d.hands.iter().filter(|h| **h).count();
        let seat = if d.seated() { "seated" } else { "sitting down" };
        parts.push(format!("driver {seat}, {hands} hands on the rim, wheel {:.2} rad", d.wheel_angle(site.world())));
    }
    for c in site.cabs().take(1) {
        let on = if c.operator.seat.belted { "belted" } else { "no belt on" };
        let whole = if c.operator.whole().is_some() { "their whole body" } else { "one block" };
        let belt = -c.belt_forces(site.world()).iter().sum::<f64>();
        parts.push(format!("operator {on}, {whole}, belt {belt:.0} N, {:.0} mm forward", 1e3 * c.slide(site.world())));
    }
    for sags in site.cabs().filter_map(|c| c.sags(site.world())) {
        let low = if sags < -0.045 { ", down on its buffer" } else { "" };
        parts.push(format!("a sprung seat stands {:+.0} mm{low}", 1e3 * sags));
    }
    for c in site.climbers() {
        let rung = c.rung().map_or_else(|| "reaching".to_owned(), |r| format!("feet on rung {r}"));
        parts.push(format!("climber {rung}, {} limbs holding{}", c.holding(), if c.wet { ", wet" } else { "" }));
    }
    for p in site.pushers() {
        let ground = if p.ice { "on ice" } else { "on concrete" };
        let (far, slid) = p.best;
        parts.push(format!(
            "a 1,500 kg truck pushed {ground}: {:.0} N, rolled {:.2} m ({far:.2} at best, the boots slid {slid:.2})",
            p.pushing(site.world()).round() + 0.0,
            p.rolled(site.world())
        ));
    }
    parts.join("; ")
}

/// The door a worker opens by its handle: where it and the handle stand, and what the hand pulls with.
fn door(site: &Site) -> Option<(String, Tone)> {
    let d = site.doorman()?.read(site.world());
    let task = match d.task {
        Task::Rest => "resting",
        Task::Reach => "reaching",
        Task::Pull => "pulling the handle",
        Task::Open => "opening",
        Task::Hold => "holding it",
        Task::Shut => "shutting",
    };
    let on = match d.on {
        Catch::Full => "shut",
        Catch::Safety => "ajar on its safety catch",
        Catch::Open => "open",
    };
    let [open, handle] = d.open.map(f64::to_degrees);
    let [opened, _, refused] = d.count;
    let line = format!(
        "door {}: {task}, {on} {open:.1}°, handle {handle:.1}°, hand {:.0} N (most {:.0}), opened {opened}, refused {refused}",
        if d.locked { "locked" } else { "unlocked" },
        d.pull[0],
        d.pull[1]
    );
    Some((line, Tone::Plain))
}

/// The workers on slopes too steep to walk: what each does, how high over the slope's foot (or under its top), and how fast.
fn slopes(site: &Site) -> impl Iterator<Item = (String, Tone)> {
    site.slopers().map(|s| {
        let (high, speed, fastest) = s.read(site.world());
        let does = match s.does {
            OnSlope::Waits(_) => "waits",
            OnSlope::Slides(..) => "slides down sitting",
            OnSlope::Scrambles(_) => "scrambles up on hands and feet",
            OnSlope::Up if s.person.fall_state() == State::Standing => "stands",
            OnSlope::Up => "gets up",
        };
        let most = if fastest.value() > 0.0 { format!(", at most {:.1}", fastest.value()) } else { String::new() };
        (format!("a worker {does}: feet {:+.2} m, {:.2} m/s{most}", high.value(), speed.value()), Tone::Plain)
    })
}

/// The comfort lines: each person's core and skin, metabolic rate, reserve and the seat's comfort value.
fn comfort(site: &Site) -> Vec<(String, Tone)> {
    let snapshot = site.people().snapshot(&|_: f64, _: f64| 0.0);
    let cab = site.cab_air().map(|air| {
        let (t, walls) = (air.temperature.to_celsius(), air.radiant.to_celsius());
        let (mist, clear) = site.cab_mist().unwrap_or((0.0, 1.0));
        let line = format!(
            "the cab in the gale, its heater on: air {t:.1} °C, walls {walls:.1} °C; breath on the glass {mist:.1} g/m², {:.0} % clear",
            100.0 * clear
        );
        (line, Tone::Plain)
    });
    snapshot
        .people
        .iter()
        .take(6)
        .enumerate()
        .map(|(i, p)| {
            let r = p.readout;
            (
                format!(
                    "person {i}: core {:.2} °C, skin {:.2} °C{}, clothes {:.0} % wet, {:.0} W, reserve {:.0} kJ, seat a_w {:.2} m/s²",
                    r.core.to_celsius(),
                    r.skin.to_celsius(),
                    if r.cold { " (cold)" } else { "" },
                    1e2 * r.wetness,
                    r.metabolic.value(),
                    r.reserve.value() / 1e3,
                    r.ride.value()
                ),
                Tone::Plain,
            )
        })
        .chain(cab)
        .collect()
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

/// A worker at a live machine: its protection, and what the current does to them.
fn shocked(s: Shocked) -> (String, Tone) {
    let guarded = match s.guarded {
        Guarded::Earthed => "earth wire whole",
        Guarded::Residual => "earth wire broken, 30 mA device",
        Guarded::Bare => "earth wire broken, no device",
    };
    let hand = match s.hand {
        [_, true, _] => "cannot let go",
        [true, ..] => "on it",
        [_, _, true] => "drawn away",
        _ => "off it",
    };
    let supply = if s.on { "on" } else { "off" };
    let (dose, stopped) = s.heart;
    let heart = if stopped { "stopped".to_owned() } else { format!("{:.0} % of what stops one", 1e2 * dose) };
    let line = format!(
        "{guarded}: supply {supply}, casing {:.0} V, {:.0} mA through them (most {:.0}), hand {hand}, heart {heart}",
        s.casing, s.current[0], s.current[1]
    );
    (line, if stopped || s.hand[1] { Tone::Bad } else { Tone::Plain })
}

/// What the runner, the jumper and the one at the beam do.
fn athletes(a: &Athletes, world: &kn_physics::World) -> (String, Tone) {
    let (speed, off) = a.runner.goes(world);
    let [now, most] = a.leaper.rise.map(|r| 1e2 * r);
    let line = format!(
        "runner: {speed:.1} m/s, {}, {} laps; jumper: {now:.0} cm up, {most:.0} at most; at the beam: head {:.0} cm lower, through {} times",
        if off { "in the air" } else { "a foot down" },
        a.runner.laps,
        1e2 * a.creeper.lower(world),
        a.creeper.through
    );
    (line, Tone::Plain)
}

/// What each of the ones with tools does.
fn tools(tools: &Tools, world: &kn_physics::World) -> Vec<(String, Tone)> {
    let (jack, nut, tank) = (tools.jack.read(world), tools.nut.read(world), tools.filler.read());
    let (fire, leads) = (tools.douser.read(world), tools.jumper.read());
    let doing = match tank.filling {
        Filling::Taking => "taking the nozzle",
        Filling::There(_) => "bringing it to the neck",
        Filling::Pouring => "filling",
        Filling::Back(_) => "hanging it up",
        Filling::Done => "done",
    };
    let burns = if fire.burning {
        format!("burning at {:.1} MW, {:.1} kW/m2 on them", fire.heat, fire.flux)
    } else {
        "out".to_owned()
    };
    let clamps = match leads.clamping {
        Clamping::Taking(k) | Clamping::Over(k) | Clamping::On(k) => format!("clamp {} of 4", k + 1),
        Clamping::Done if leads.turned => format!("the starter turned at {:.1} V", leads.cranked),
        Clamping::Done => "all on, the last one sparked".to_owned(),
    };
    vec![
        (
            format!(
                "jack: up {:.0} mm in {} strokes, {:.0} bar, {:.1} kN on it, {:.0} N on the lever{}",
                jack.out.max(0.0),
                jack.strokes,
                jack.pressure,
                jack.load,
                jack.push,
                if jack.open { ", let down" } else { "" }
            ),
            Tone::Plain,
        ),
        (
            format!(
                "wrench: {:.0} Nm, the bolt pulls {:.0} kN, {:.0} N on the wrench{}",
                nut.torque,
                nut.pull,
                nut.push,
                if nut.clicked { ", clicked" } else { "" }
            ),
            if nut.clicked { Tone::Good } else { Tone::Plain },
        ),
        (
            format!(
                "nozzle: {doing}, {:.1} L in, {:.1} L to go, {:.1} L spilled",
                tank.litres, tank.lacks, tank.spilled
            ),
            if tank.spilled > 0.01 { Tone::Bad } else { Tone::Plain },
        ),
        (
            format!(
                "fire: {burns}; {:.1} kg of powder at {:.0} bar, pushes back with {:.0} N",
                fire.powder, fire.gauge, fire.recoil
            ),
            if fire.burning { Tone::Bad } else { Tone::Good },
        ),
        (
            format!(
                "jump leads: {clamps}; flat battery {:.1} V, donor {:.1} V, {:.0} A",
                leads.volts[0], leads.volts[1], leads.amps
            ),
            Tone::Plain,
        ),
    ]
}

/// A worker at a drive shaft: what is over it, and what it has of their clothes.
fn reached(r: Reached) -> (String, Tone) {
    let cover = match r.cover {
        Cover::Chained => "guard on its chain",
        Cover::Seized => "guard seized to its shaft",
        Cover::Bare => "bare shaft",
    };
    let sleeve = match r.clothes {
        [0, 0] => "sleeve free".to_owned(),
        [_, 0] => format!("sleeve caught, {:.0} N at most", r.most),
        _ => format!("sleeve torn off at {:.0} N", r.most),
    };
    let feet = if r.fallen { ", off their feet" } else { "" };
    let tone = if r.clothes == [0, 0] { Tone::Plain } else { Tone::Bad };
    (format!("{cover} at {:.0} rpm: {sleeve}{feet}", r.turns), tone)
}

/// The panel's lines.
pub(crate) fn lines(lab: &Lab) -> Vec<(String, Tone)> {
    let site = &lab.site;
    let frames = &lab.frames;
    let [person, worst] = avg_worst(frames.iter().map(kn_stress::person::SiteSplit::person));
    let [control, _] = avg_worst(frames.iter().map(|f| f.control));
    let [physics, _] = avg_worst(frames.iter().map(|f| f.physics));
    let [crowd, _] = avg_worst(frames.iter().map(|f| f.crowd));
    let seconds = kn_stress::time_of(site.steps(), kn_stress::DT_COUPLED);
    let title = PersonBench::numbered(lab.bench)
        .map_or_else(|| format!("{} x{}", lab.kind.name(), lab.scale), |b| b.name().to_owned());
    let mut out = vec![(
        format!(
            "bench {}: {title}, {} bodies, {seconds:.0} s ({} of {WINDOW} frames)",
            lab.bench,
            site.world().bodies().count(),
            frames.len()
        ),
        Tone::Plain,
    )];
    if lab.bench == 6 {
        let (average, most) = (allowed(lab), lab.kind.budget().worst);
        let tone = |pass: bool| if pass { Tone::Good } else { Tone::Bad };
        out.push((format!("person average {person:.3} ms (allowed {average})"), tone(person <= average)));
        out.push((format!("person worst {worst:.3} ms (allowed {most} at x1)"), tone(worst <= most)));
    } else {
        out.push((format!("person average {person:.3} ms, worst {worst:.3} ms"), Tone::Plain));
    }
    out.push((format!("controllers {control:.3}, bodies' step {physics:.3}, crowd {crowd:.3} ms"), Tone::Plain));
    out.push((people(site), Tone::Plain));
    out.extend(door(site));
    out.extend(slopes(site));
    if site.gale().on() {
        let (wind, push) = site.gale().blows();
        let line = format!("the blower: {:.1} m/s in their faces, {:.0} N on the first", wind.value(), push.value());
        out.push((line, Tone::Plain));
    }
    if !site.people().crowd().is_empty() {
        let [f, r, k, s] = site.people().crowd().counts();
        let seam = site.near().seam();
        out.push((
            format!("crowd {f} full, {r} reduced, {k} kinematic, {s} statistical; seam worst {:.1e} m", seam.position),
            Tone::Plain,
        ));
    }
    if lab.overlay == Overlay::Comfort {
        out.extend(comfort(site));
    }
    out.extend(site.live().map(|l| l.read(site.world())).into_iter().flatten().map(shocked));
    out.extend(site.athletes().map(|a| athletes(a, site.world())));
    out.extend(site.tools().map_or(Vec::new(), |t| tools(t, site.world())));
    out.extend(site.shafts().map(|s| s.read(site.world())).into_iter().flatten().map(reached));
    if let Some((kind, scale, [one, ten])) = lab.checked {
        let same = one.is_some() && one == ten;
        let does = if same { "goes the same to the last bit" } else { "goes DIFFERENTLY" };
        out.push((
            format!("{} x{scale} {does} on 1 thread and on 10", kind.name()),
            if same { Tone::Good } else { Tone::Bad },
        ));
    }
    if !lab.note.is_empty() {
        out.push((lab.note.clone(), Tone::Bad));
    }
    out.truncate(LINES - 1);
    out.push((
        "keys: 1-9 and 0 bench, R reset, P push, B block on the head, C a load on the chest, L lightning, N wind blower, arrows steer, U belt, I wet rungs, X breaks a rung, K supply off, bench 3's door locked, or bench 8's jack down, Tab scene, [ ] scale, H hash, V eyes, O overlay, \
         F3 panel"
            .to_owned(),
        Tone::Plain,
    ));
    out
}

pub(crate) fn spawn(mut commands: Commands) {
    commands
        .spawn((
            Panel,
            Text::new(""),
            TextFont { font_size: FontSize::Px(14.0), ..default() },
            TextColor(Tone::Plain.colour()),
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
                    TextColor(Tone::Plain.colour()),
                ));
            }
        });
}

/// Writes the lines into the panel, and shows or hides it.
pub(crate) fn refresh(
    lab: Res<LabRes>,
    mut panel: Query<&mut Visibility, With<Panel>>,
    mut spans: Query<(&PanelLine, &mut TextSpan, &mut TextColor)>,
) {
    if let Ok(mut v) = panel.single_mut() {
        *v = if lab.0.panel { Visibility::Inherited } else { Visibility::Hidden };
    }
    let l = lines(&lab.0);
    for (line, mut span, mut colour) in &mut spans {
        let (text, tone) = l.get(line.0).cloned().unwrap_or_default();
        **span = if text.is_empty() { String::new() } else { kn_shell::text::ascii(&text) + "\n" };
        colour.0 = tone.colour();
    }
}
