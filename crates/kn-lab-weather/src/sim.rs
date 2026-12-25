//! The lab's bench: picked, given its weather and scaled by keys, built, skipped ahead when asked, and stepped for
//! one frame's four steps every frame, each frame's time kept for the panel.

use std::time::Instant;

use bevy::prelude::*;
use kn_math::DVec3;
use kn_shell::camera::Flyer;
use kn_stress::weather::bench::determinism;
use kn_stress::weather::tarped::{How, Tarped};
use kn_stress::weather::woods::Woods;
use kn_stress::weather::{
    Avalanche, Bridge, Crossing, Lanes, MastYard, Morning, Plough, Ploughing, Scenario, Snowed, Stand, Storm,
    StormSplit, WeatherBench, WeatherKind,
};
use kn_units::{Meters, Seconds};
use kn_weather_lightning::{LightningStrikeEvent, Target, TargetKind};
use kn_weather_synoptic::Forecast;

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
    /// Counts the builds, so the map knows to make itself again.
    pub(crate) build: u32,
    /// The last skip: how far, and its wall time, s.
    pub(crate) skipped: Option<(f64, f64)>,
    /// The last hash check: one thread's and ten's.
    pub(crate) hashes: Option<[Option<u64>; 2]>,
    /// The last strike seen.
    pub(crate) last: Option<LightningStrikeEvent>,
    /// The weather's clock when it landed, s.
    pub(crate) landed: f64,
    /// The strikes landed since the bolts were last drawn: a picture may come after several beats.
    pub(crate) fresh: Vec<LightningStrikeEvent>,
    /// Bench 1's forecast, once issued.
    pub(crate) forecast: Option<Forecast>,
    /// Bench 4's cold-start stand, and whether its engines have been told to start.
    pub(crate) stand: Option<Stand>,
    pub(crate) cranked: bool,
    /// Bench 3's braking lanes.
    pub(crate) lanes: Option<Lanes>,
    /// Bench 3's roads with a bridge in them: bare, then gritted.
    pub(crate) bridges: Vec<Bridge>,
    /// Bench 4's wood in a gale.
    pub(crate) woods: Option<Woods>,
    /// Bench 4's load under a tarpaulin.
    pub(crate) tarped: Option<Tarped>,
    /// Bench 3's snowplough and its field.
    pub(crate) plough: Option<Plough>,
    /// Bench 3's two snowed-up slopes over a road.
    pub(crate) avalanche: Option<Avalanche>,
    /// Bench 3's snowed-up pickups and shed.
    pub(crate) snowed: Option<Snowed>,
    /// Bench 5's mast yard, and whether the town's arresters are on.
    pub(crate) masts: Option<MastYard>,
    pub(crate) guarded: bool,
    /// Whether an earthed wire is strung over its lines.
    pub(crate) wired: bool,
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
            build: 0,
            skipped: None,
            hashes: None,
            last: None,
            landed: 0.0,
            fresh: Vec::new(),
            forecast: None,
            stand: None,
            cranked: false,
            lanes: None,
            plough: None,
            avalanche: None,
            snowed: None,
            bridges: Vec::new(),
            woods: None,
            tarped: None,
            masts: None,
            guarded: true,
            wired: false,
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

    /// Puts bench 4's engines on the stand, soaked at the air's temperature over the map's centre; none on another bench.
    fn soak(&mut self) {
        let grid = self.storm.weather().grid();
        let half = Meters::new(0.5 * crate::map::real(grid.size()) * grid.spacing().value());
        let air = self.storm.weather().weather(half, half).map(|s| s.temperature);
        self.stand = air.filter(|_| self.bench == WeatherBench::Wind).map(Stand::new);
        self.cranked = false;
    }

    /// Skips the weather `by` seconds ahead, timing it.
    pub(crate) fn skip(&mut self, by: f64) {
        let started = Instant::now();
        self.storm.skip_by(Seconds::new(by));
        self.skipped = Some((by, started.elapsed().as_secs_f64()));
        self.soak();
    }
}

#[cfg(test)]
impl Lab {
    /// Asks for `bench` in clear weather, as its key and `C` do.
    pub(crate) fn ask(&mut self, bench: WeatherBench) {
        (self.bench, self.scenario, self.rebuild) = (bench, Scenario::Clear, true);
    }

    /// Asks for a live strike, as `L` does.
    pub(crate) const fn call(&mut self) {
        self.asked = self.asked.saturating_add(1);
    }
}

/// Where a bench is looked at from, and what at, lab units: the whole map from high over its south edge; the yard, the site and the stands near by,
/// under the readings at the picture's top.
const fn view(bench: WeatherBench) -> (DVec3, DVec3) {
    match bench {
        WeatherBench::Sky => (DVec3::new(0.0, 33.0, 58.0), DVec3::new(0.0, 26.4, 16.0)),
        WeatherBench::Ground => (DVec3::new(-20.0, 62.0, 112.0), DVec3::new(-20.0, 24.0, 16.0)),
        WeatherBench::Wind => (DVec3::new(0.0, 32.0, 108.0), DVec3::new(0.0, 22.0, 50.0)),
        WeatherBench::Map | WeatherBench::Lightning | WeatherBench::Monster(..) => {
            (DVec3::new(0.0, 95.0, 120.0), DVec3::ZERO)
        }
    }
}

/// Puts the camera where the bench is seen from, when it comes on; it stays where it was flown to while the bench does.
pub(crate) fn aim(lab: Res<Lab>, mut camera: Query<&mut Flyer>, mut last: Local<Option<u32>>) {
    let now = Some(lab.bench.number());
    if *last == now {
        return;
    }
    if let Ok(mut flyer) = camera.single_mut() {
        let (eye, middle) = view(lab.bench);
        flyer.aim(eye, middle);
        *last = now;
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

/// The keys: a bench by its number, its weather, bench 6's scene and scale, a skip, a hash check, the bench built
/// again.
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
    if keys.just_pressed(KeyCode::KeyK) && lab.stand.is_some() {
        if lab.cranked {
            lab.soak();
        }
        lab.cranked = true;
    }
    if let Some(worn) = lab.lanes.as_ref().map(Lanes::worn) {
        // B brakes them again, N on the other treads.
        let other = keys.just_pressed(KeyCode::KeyN);
        if other || keys.just_pressed(KeyCode::KeyB) {
            lab.lanes = Some(Lanes::new(worn != other));
        }
    }
    if keys.just_pressed(KeyCode::KeyN) {
        lab.tarped = lab.tarped.take().map(|t| Tarped::new(t.how().next()));
    }
    if keys.just_pressed(KeyCode::KeyB) && (lab.stand.is_some() || lab.storm.yard().is_some()) {
        lab.storm.let_fall();
    }
    if keys.just_pressed(KeyCode::KeyU) {
        lab.storm.try_window();
    }
    if keys.just_pressed(KeyCode::KeyI) {
        lab.storm.heat(shift);
    }
    if keys.just_pressed(KeyCode::KeyJ) {
        lab.storm.try_hood(shift);
    }
    if keys.just_pressed(KeyCode::KeyP) && lab.plough.is_some() {
        lab.plough = Plough::new();
    }
    if keys.just_pressed(KeyCode::KeyY) && lab.avalanche.is_some() {
        lab.avalanche = Avalanche::new();
    }
    if keys.just_pressed(KeyCode::KeyU) && lab.snowed.is_some() {
        lab.snowed = Snowed::new();
    }
    if keys.just_pressed(KeyCode::KeyF) && lab.bench == WeatherBench::Ground {
        lab.bridges = roads();
    }
    if keys.just_pressed(KeyCode::KeyF) && lab.bench == WeatherBench::Wind {
        lab.woods = Woods::new();
    }
    if keys.just_pressed(KeyCode::KeyM)
        && let Some(masts) = &mut lab.masts
    {
        masts.round();
    }
    if keys.just_pressed(KeyCode::KeyG) && lab.storm.town().is_some() {
        lab.guarded = !lab.guarded;
        let on = lab.guarded;
        lab.storm.guard_town(on);
    }
    if keys.just_pressed(KeyCode::KeyO) && lab.storm.town().is_some() {
        lab.wired = !lab.wired;
        let on = lab.wired;
        lab.storm.wire_town(on);
    }
    if keys.just_pressed(KeyCode::KeyR) {
        lab.rebuild = true;
    }
    if keys.just_pressed(KeyCode::KeyL) && !lab.storm.targets().is_empty() {
        lab.asked = lab.asked.saturating_add(1);
    }
}

/// Bench 3's two roads with a bridge in them: bare, then gritted.
fn roads() -> Vec<Bridge> {
    [false, true].into_iter().filter_map(Bridge::new).collect()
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
    lab.fresh.clear();
    lab.rebuild = false;
    lab.asked = 0;
    lab.live = 0;
    lab.lanes = (bench == WeatherBench::Ground).then(|| Lanes::new(false));
    lab.plough = (bench == WeatherBench::Ground).then(Plough::new).flatten();
    lab.avalanche = (bench == WeatherBench::Ground).then(Avalanche::new).flatten();
    lab.snowed = (bench == WeatherBench::Ground).then(Snowed::new).flatten();
    lab.bridges = if bench == WeatherBench::Ground { roads() } else { Vec::new() };
    lab.woods = (bench == WeatherBench::Wind).then(Woods::new).flatten();
    lab.tarped = (bench == WeatherBench::Wind).then(|| Tarped::new(How::New));
    lab.masts = (bench == WeatherBench::Lightning).then(MastYard::default);
    lab.guarded = true;
    lab.wired = false;
    lab.soak();
}

/// Whether a bench was built since this was last asked: what stands on it is drawn at once, with the clock held too.
pub(crate) fn fresh(lab: Res<Lab>, mut last: Local<Option<u32>>) -> bool {
    last.replace(lab.build) != Some(lab.build)
}

/// The target live strike `n` aims at: every fifth a crane or one of a site's vehicles, the rest spans spread over the feeders
/// by a stride, so the guarded and the unguarded feeders both take them; with no lines, a vehicle every time.
fn aimed(targets: &[Target], n: u64) -> u64 {
    let pick = |kind: TargetKind, k: u64| {
        let of: Vec<u64> = (0..).zip(targets).filter(|(_, t)| t.kind == kind).map(|(i, _)| i).collect();
        let count = u64::try_from(of.len()).unwrap_or(0).max(1);
        of.get(usize::try_from(k % count).unwrap_or(0)).copied().unwrap_or(0)
    };
    let lines = targets.iter().any(|t| t.kind == TargetKind::Line);
    if !lines {
        pick(TargetKind::Machine, n)
    } else if n % 5 == 4 {
        pick(TargetKind::Machine, n / 5)
    } else {
        pick(TargetKind::Line, n.wrapping_mul(LIVE_STRIDE))
    }
}

/// The live strikes asked for, each on the town after the beat's own, held or not, so its bolt is drawn.
pub(crate) fn strike(mut lab: ResMut<Lab>) {
    let lab = &mut *lab;
    while lab.asked > 0 {
        lab.asked = lab.asked.saturating_sub(1);
        let n = lab.live;
        lab.live = lab.live.wrapping_add(1);
        if let Some(strike) = lab.storm.strike_live(aimed(lab.storm.targets(), n)) {
            lab.last = Some(strike);
            lab.landed = lab.storm.now().value();
            lab.fresh.push(strike);
        }
    }
}

/// One beat's four steps, in full, and their times; nothing on W4.
pub(crate) fn step(mut lab: ResMut<Lab>, time: Res<Time<Real>>) {
    if lab.skipping() {
        return;
    }
    // The mud site's beat costs many times a pickup's stop or the plough's: the weather and the site wait for them.
    let lab = &mut *lab;
    let lanes = lab.lanes.as_mut().filter(|lanes| lanes.busy());
    let plough = lab.plough.as_mut().filter(|p| p.doing() != Ploughing::Shut);
    let busy = lab.bridges.iter().any(|road| road.doing() != Crossing::Stood);
    let avalanche = lab.avalanche.as_mut().filter(|snow| !snow.over());
    let snowed = lab.snowed.as_mut().filter(|yard| yard.doing() != Morning::Over);
    if lanes.is_some() || plough.is_some() || avalanche.is_some() || snowed.is_some() || busy {
        lanes.into_iter().for_each(Lanes::beat);
        plough.into_iter().for_each(Plough::beat);
        avalanche.into_iter().for_each(Avalanche::beat);
        snowed.into_iter().for_each(Snowed::beat);
        lab.bridges.iter_mut().for_each(Bridge::beat);
        return;
    }
    if let Some(masts) = &mut lab.masts {
        masts.beat();
    }
    let start = Instant::now();
    let split = lab.storm.frame();
    lab.woods.iter_mut().for_each(Woods::beat);
    lab.tarped.iter_mut().for_each(Tarped::beat);
    if lab.cranked
        && let Some(stand) = &mut lab.stand
    {
        stand.beat();
    }
    let total = start.elapsed().as_secs_f64() * 1e3;
    lab.frames.push(Frame { total, split, real: time.delta_secs_f64() * 1e3 });
    lab.fresh.extend_from_slice(lab.storm.struck());
    if let Some(strike) = lab.storm.struck().last().copied() {
        lab.last = Some(strike);
        lab.landed = lab.storm.now().value();
    }
    if lab.frames.len() > WINDOW {
        lab.frames.remove(0);
    }
}
