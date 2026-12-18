//! The lab's bench: picked, given its weather and scaled by keys, built, skipped ahead when asked, and stepped for
//! one frame's four steps every frame, each frame's time kept for the panel.

use std::time::Instant;

use bevy::prelude::*;
use kn_shell::camera::Flyer;
use kn_stress::weather::bench::determinism;
use kn_stress::weather::{Scenario, Storm, StormSplit, WeatherBench, WeatherKind};
use kn_units::Seconds;
use kn_weather_lightning::{LightningStrikeEvent, Target, TargetKind};

/// Frames the panel's averages and worsts run over.
const WINDOW: usize = 120;

/// What `T` and `Shift+T` skip, s.
const HOUR: f64 = 3_600.0;
const DAY: f64 = 86_400.0;

/// The live strikes' stride through the town's spans, a prime past a feeder's 50 spans, so they go round the feeders.
const LIVE_STRIDE: u64 = 1_009;

/// Frames `H` runs each side of its hash check.
const CHECKED: u32 = 60;

/// A frame's times, ms: its whole, and by side.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Frame {
    pub(crate) total: f64,
    pub(crate) split: StormSplit,
    /// The real time since the frame before, ms: the game's whole frame, drawing and all.
    pub(crate) real: f64,
}

/// The lab's state.
#[derive(Resource)]
pub(crate) struct Lab {
    pub(crate) storm: Storm,
    pub(crate) bench: WeatherBench,
    pub(crate) scenario: Scenario,
    /// The last frames' times, oldest first.
    pub(crate) frames: Vec<Frame>,
    pub(crate) paused: bool,
    /// Counts the builds, so the map knows to make itself again.
    pub(crate) build: u32,
    /// The last skip: how far, and its wall time, s.
    pub(crate) skipped: Option<(f64, f64)>,
    /// The last hash check: one thread's and ten's.
    pub(crate) hashes: Option<[Option<u64>; 2]>,
    /// The last strike seen.
    pub(crate) last: Option<LightningStrikeEvent>,
    /// Asked to build the bench again.
    rebuild: bool,
    /// Live strikes asked for (`L`) and not yet made, and those made since the build.
    asked: u32,
    live: u64,
}

impl Lab {
    /// The lab on bench 1, the map, under a storm front.
    pub(crate) fn new() -> Self {
        let (bench, scenario) = (WeatherBench::Map, Scenario::StormFront);
        Self {
            storm: bench.build(scenario),
            bench,
            scenario,
            frames: Vec::new(),
            paused: false,
            build: 0,
            skipped: None,
            hashes: None,
            last: None,
            rebuild: false,
            asked: 0,
            live: 0,
        }
    }

    /// The monster scene and scale bench 6 is on, if it is on it.
    pub(crate) const fn monster(&self) -> Option<(WeatherKind, u32)> {
        match self.bench {
            WeatherBench::Monster(kind, k) => Some((kind, k)),
            _ => None,
        }
    }

    /// Whether the bench is W4, whose frames are each a day's skip.
    fn skipping(&self) -> bool {
        matches!(self.monster(), Some((WeatherKind::Skip, _)))
    }

    /// Skips the weather `by` seconds ahead, timing it.
    fn skip(&mut self, by: f64) {
        let started = Instant::now();
        self.storm.skip_by(Seconds::new(by));
        self.skipped = Some((by, started.elapsed().as_secs_f64()));
    }
}

/// A soft daylight and a sky; the map is drawn unlit, in its overlay's own colours.
pub(crate) fn spawn_light(mut commands: Commands) {
    commands.insert_resource(ClearColor(Color::srgb(0.07, 0.08, 0.1)));
    commands.insert_resource(GlobalAmbientLight { brightness: 400.0, ..default() });
}

/// Puts the camera high over the map's south edge, looking at its middle.
pub(crate) fn aim(mut camera: Query<(&mut Flyer, &mut Transform)>) {
    for (mut flyer, mut t) in &mut camera {
        flyer.aim(&mut t, Vec3::new(0.0, 95.0, 120.0), Vec3::ZERO);
    }
}

/// The largest scale bench 6 builds a monster scene at: W1 and W5 carry T5's vehicles across the map, so ×2.
const fn largest(kind: WeatherKind) -> u32 {
    if matches!(kind, WeatherKind::Front | WeatherKind::Everything) { 2 } else { 8 }
}

/// The monster scene after `kind`, round from W5 to W1.
fn after(kind: WeatherKind) -> WeatherKind {
    let all = WeatherKind::ALL;
    let at = all.iter().position(|k| *k == kind).unwrap_or(0);
    all.get(at + 1).copied().unwrap_or(WeatherKind::Front)
}

/// Bench 6's monster scene and scale after the keys.
fn monster_keys(keys: &ButtonInput<KeyCode>, (kind, k): (WeatherKind, u32)) -> (WeatherKind, u32) {
    let mut next = (kind, k);
    if keys.just_pressed(KeyCode::Tab) {
        let kind = after(kind);
        next = (kind, k.min(largest(kind)));
    }
    if keys.just_pressed(KeyCode::BracketLeft) && next.1 > 1 {
        next.1 /= 2;
    }
    if keys.just_pressed(KeyCode::BracketRight) && next.1 < largest(next.0) {
        next.1 *= 2;
    }
    next
}

/// The keys: a bench by its number, its weather, bench 6's scene and scale, a skip, a pause, a hash check, the bench
/// built again.
pub(crate) fn keys(keys: Res<ButtonInput<KeyCode>>, mut lab: ResMut<Lab>) {
    let digits = [KeyCode::Digit1, KeyCode::Digit2, KeyCode::Digit3, KeyCode::Digit4, KeyCode::Digit5, KeyCode::Digit6];
    for (n, key) in (1..).zip(digits) {
        if keys.just_pressed(key)
            && let Some(bench) = WeatherBench::numbered(n)
        {
            lab.bench = bench;
            lab.rebuild = true;
        }
    }
    if keys.just_pressed(KeyCode::KeyC) && lab.bench.takes_scenario() {
        lab.scenario = lab.scenario.next();
        lab.rebuild = true;
    }
    if let Some(now) = lab.monster() {
        let next = monster_keys(&keys, now);
        if next != now {
            lab.bench = WeatherBench::Monster(next.0, next.1);
            lab.rebuild = true;
        }
        if keys.just_pressed(KeyCode::KeyH) {
            lab.hashes = Some(determinism(next.0, next.1, if next.0 == WeatherKind::Skip { 1 } else { CHECKED }));
        }
    }
    let shift = keys.any_pressed([KeyCode::ShiftLeft, KeyCode::ShiftRight]);
    if keys.just_pressed(KeyCode::KeyT) {
        lab.skip(if shift { DAY } else { HOUR });
    }
    if keys.just_pressed(KeyCode::Space) {
        if lab.skipping() {
            lab.skip(DAY);
        } else {
            lab.paused = !lab.paused;
        }
    }
    if keys.just_pressed(KeyCode::KeyR) {
        lab.rebuild = true;
    }
    if keys.just_pressed(KeyCode::KeyL) && lab.storm.town().is_some() {
        lab.asked = lab.asked.saturating_add(1);
    }
}

/// Builds the bench again when asked.
pub(crate) fn rebuild(mut lab: ResMut<Lab>) {
    if !lab.rebuild {
        return;
    }
    let (bench, scenario) = (lab.bench, lab.scenario);
    lab.storm = bench.build(scenario);
    lab.frames.clear();
    lab.build = lab.build.wrapping_add(1);
    lab.skipped = None;
    lab.hashes = None;
    lab.last = None;
    lab.rebuild = false;
    lab.asked = 0;
    lab.live = 0;
}

/// The target live strike `n` aims at: every fifth a crane, the rest spans spread over the feeders by a stride, so
/// the guarded and the unguarded feeders both take them.
fn aimed(targets: &[Target], n: u64) -> u64 {
    let pick = |kind: TargetKind, k: u64| {
        let of: Vec<u64> = (0..).zip(targets).filter(|(_, t)| t.kind == kind).map(|(i, _)| i).collect();
        let count = u64::try_from(of.len()).unwrap_or(0).max(1);
        of.get(usize::try_from(k % count).unwrap_or(0)).copied().unwrap_or(0)
    };
    if n % 5 == 4 { pick(TargetKind::Machine, n / 5) } else { pick(TargetKind::Line, n.wrapping_mul(LIVE_STRIDE)) }
}

/// The live strikes asked for, each on the town after the frame's own (paused or not), so its bolt is drawn.
fn strike_live(lab: &mut Lab) {
    while lab.asked > 0 {
        lab.asked = lab.asked.saturating_sub(1);
        let n = lab.live;
        lab.live = lab.live.wrapping_add(1);
        if let Some(strike) = lab.storm.strike_town(aimed(lab.storm.targets(), n)) {
            lab.last = Some(strike);
        }
    }
}

/// One frame's four steps, in full, and their times; nothing while paused or on W4.
pub(crate) fn step(mut lab: ResMut<Lab>, time: Res<Time<Real>>) {
    if lab.paused || lab.skipping() {
        strike_live(&mut lab);
        return;
    }
    let start = Instant::now();
    let split = lab.storm.frame();
    let total = start.elapsed().as_secs_f64() * 1e3;
    lab.frames.push(Frame { total, split, real: time.delta_secs_f64() * 1e3 });
    if let Some(strike) = lab.storm.struck().last().copied() {
        lab.last = Some(strike);
    }
    if lab.frames.len() > WINDOW {
        lab.frames.remove(0);
    }
    strike_live(&mut lab);
}
