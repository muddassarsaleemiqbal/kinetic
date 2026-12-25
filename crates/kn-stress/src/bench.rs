//! The stress bench's measurements: a scene at a scale stepped for a number of 60 fps frames (or until a wall-clock
//! cap), each frame's simulation time split by solver, against its budget (plan, section 17.3); its memory; and its
//! state's hash at the thread pool's width and at one thread.

use std::time::Instant;

use serde::Serialize;

use crate::scene::{HUNDRED, Kind, Per, build};

/// One scene at one scale, measured.
#[derive(Clone, Debug, Default, Serialize)]
pub struct Measure {
    /// The scene's short name.
    pub scene: String,
    /// Its scale.
    pub scale: u32,
    /// Bodies, joints, loop joints, network nodes and elements, networks.
    pub size: [usize; 6],
    /// Moving rigid parts and real joints (`Info::moving`).
    pub moving: [usize; 2],
    /// Frames run (the last perhaps cut short by the cap, and then counted at its steps' mean).
    pub frames: u32,
    /// World steps run.
    pub steps: u32,
    /// World steps in a frame.
    pub steps_per_frame: u32,
    /// Whether the wall-clock cap stopped it before its frames.
    pub capped: bool,
    /// Building it, ms.
    pub build_ms: f64,
    /// The simulation's time in a frame, average over every frame and worst after the first, ms.
    pub frame_ms: [f64; 2],
    /// The first frame, ms: the networks' first factorisations and their first solves from rest, the scene's load
    /// rather than a frame of play, so it is kept out of the worst frame and the hitches and shown on its own.
    pub first_ms: f64,
    /// One step's network time (solves, commits, ports), average and worst, ms.
    pub network_step_ms: [f64; 2],
    /// One step of the world, average and worst, ms.
    pub world_step_ms: [f64; 2],
    /// The worst frame after the first with a topology change (a switch, fuse, relay, breaker or fault), ms.
    pub hitch_ms: Option<f64>,
    /// A frame's time by solver, average: physics, networks, coupling, the scene's controls, ms.
    pub split_ms: [f64; 4],
    /// Resident memory after building and at the end, MB.
    pub memory_mb: [f64; 2],
    /// What happened in it.
    pub status: String,
    /// Trees whose motion could not be integrated, failed and unconverged network solves, and contact constraints the
    /// packed solver left unsettled (`kn_physics::World::unsettled`).
    pub faults: [u64; 4],
    /// The widest any loop joint stood open at a step's end over the run, m (`kn_physics::World::worst_loop_gap`).
    pub loop_gap: f64,
    /// Network solves and commits that converged only in short steps, network parts that could not be factorised,
    /// and inputs the world refused for not being finite: none is a fault, and each is reported.
    pub folds: [u64; 3],
    /// The state's hash at the end.
    pub hash: String,
    /// The five slowest frames after the first, slowest first: (frame index from 0, after any warm-up; ms).
    pub slowest: Vec<(usize, f64)>,
    /// Every frame's time and every world step's, in order, ms: the scene is deterministic, so frame `k` does the same
    /// work in every run, and the least of each over runs leaves out what the system took (`kn-loadbench`,
    /// decisions §58).
    pub each_frame: Vec<f64>,
    /// Every world step's time, in order, ms (as [`Measure::each_frame`]).
    pub each_step: Vec<f64>,
}

/// One budget line: what, the value, the limit, whether it passes.
#[derive(Clone, Debug, Serialize)]
pub struct Line {
    /// What is measured.
    pub what: String,
    /// The value, ms.
    pub value: f64,
    /// The limit, ms.
    pub limit: f64,
    /// Whether the value is within the limit.
    pub pass: bool,
}

impl Line {
    /// Its value against its limit, as printed: `12.345 ms  (budget 2 ms)`, or a count of faults, none allowed.
    #[must_use]
    pub fn describe(&self) -> String {
        if self.what == "faults" {
            format!("{:>9}     (none allowed)", self.value)
        } else {
            format!("{:>9.3} ms  (budget {} ms)", self.value, self.limit)
        }
    }
}

/// Resident memory now, MB (0 if unknown).
#[must_use]
pub fn resident_mb() -> f64 {
    memory_stats::memory_stats()
        .map_or(0.0, |m| f64::from(u32::try_from(m.physical_mem / 1024).unwrap_or(u32::MAX)) / 1024.0)
}

/// Milliseconds since `t`.
fn ms(t: Instant) -> f64 {
    t.elapsed().as_secs_f64() * 1e3
}

/// The five slowest of `frames` from index `from` on, slowest first, with their indices.
fn slowest(frames: &[f64], from: usize) -> Vec<(usize, f64)> {
    let mut all: Vec<(usize, f64)> = frames.iter().copied().enumerate().skip(from).collect();
    all.sort_by(|a, b| b.1.total_cmp(&a.1).then(a.0.cmp(&b.0)));
    all.truncate(5);
    all
}

/// Average and worst of `xs`.
fn avg_worst(xs: &[f64]) -> [f64; 2] {
    let n = f64::from(u32::try_from(xs.len().max(1)).unwrap_or(u32::MAX));
    [xs.iter().sum::<f64>() / n, xs.iter().copied().fold(0.0, kn_math::det::max)]
}

/// How long a run is: `warm` frames run first and kept out of every figure but the first frame, then `frames`
/// measured (at least the scene's [`Kind::event_frames`]), stopping early once `cap_s` seconds of wall clock have
/// passed (no cap if it is not positive).
#[derive(Clone, Copy, Debug)]
pub struct Run {
    /// Frames measured.
    pub frames: u32,
    /// The wall clock's limit, s; none if not positive.
    pub cap_s: f64,
    /// Frames run before measuring, to measure a settled scene.
    pub warm: u32,
}

/// Builds `kind` at `scale` from `seed` and steps it for as long as `want` says, for the quality gate's long runs
/// (row S3): its stretches' frames, average and worst frame, and the memory each ended with. The scene is built once
/// and stepped a frame at a time, as the game does, so a leak or a drift shows as the stretches go on. The frames
/// are `Frame::plain`: this reader asks a scene for nothing but its time, so row R5's accounts are not proved here
/// until a scene passes its own `balanced()` (and `Frame::accounted` where it keeps an energy account).
#[must_use]
pub fn soak(kind: Kind, scale: u32, seed: u64, want: &crate::soak::Soak) -> crate::soak::Soaked {
    let mut scene = build(kind, scale, seed);
    let per = scene.info().steps_per_frame.max(1);
    let multi = scene.is_parallel_frame();
    crate::soak::soak(want, || {
        let ms = if multi { scene.step_frame().0 } else { (0..per).map(|_| scene.step().total()).sum() };
        crate::soak::Frame::plain(ms)
    })
}

/// Measures `kind` at `scale` from `seed` over `run`.
#[must_use]
pub fn measure(kind: Kind, scale: u32, seed: u64, run: Run) -> Measure {
    let Run { frames, cap_s, warm } = run;
    let frames = frames.max(kind.event_frames());
    let t = Instant::now();
    let mut scene = build(kind, scale, seed);
    let build_ms = ms(t);
    let after_build = resident_mb();
    let info = scene.info();
    let per = info.steps_per_frame.max(1);
    let multi = scene.is_parallel_frame();
    let (mut frame, mut net, mut world, mut hitches) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    let mut split = [0.0; 4];
    let mut first_ms = None;
    for _ in 0..warm {
        let total = if multi { scene.step_frame().0 } else { (0..per).map(|_| scene.step().total()).sum() };
        first_ms.get_or_insert(total);
    }
    let started = Instant::now();
    let mut capped = false;
    let mut loop_gap = 0.0_f64;
    for _ in 0..frames {
        let (total, event, ran) = if multi {
            let (w, s) = scene.step_frame();
            let inv = 1.0 / f64::from(per);
            for _ in 0..per {
                net.push((s.networks + s.coupling) * inv);
                world.push(s.physics * inv);
            }
            split[0] += s.physics;
            split[1] += s.networks;
            split[2] += s.coupling;
            split[3] += s.control;
            loop_gap = kn_math::det::max(loop_gap, scene.metrics().loop_gap);
            if cap_s > 0.0 && started.elapsed().as_secs_f64() > cap_s {
                capped = true;
            }
            (w, s.event, per)
        } else {
            let (mut total, mut event, mut ran) = (0.0, false, 0);
            for _ in 0..per {
                ran += 1;
                let s = scene.step();
                total += s.total();
                net.push(s.networks + s.coupling);
                world.push(s.physics);
                split[0] += s.physics;
                split[1] += s.networks;
                split[2] += s.coupling;
                split[3] += s.control;
                event |= s.event;
                loop_gap = kn_math::det::max(loop_gap, scene.metrics().loop_gap);
                if cap_s > 0.0 && started.elapsed().as_secs_f64() > cap_s {
                    capped = true;
                    break;
                }
            }
            (total * f64::from(per) / f64::from(ran.max(1)), event, ran)
        };
        let _ = ran;
        frame.push(total);
        if event && (frame.len() > 1 || warm > 0) {
            hitches.push(total);
        }
        if capped {
            break;
        }
    }
    let done = u32::try_from(frame.len()).unwrap_or(u32::MAX);
    let steps = u32::try_from(world.len()).unwrap_or(u32::MAX);
    let n = f64::from(done.max(1));
    let m = scene.metrics();
    let [nodes, elements] = m.network_size;
    Measure {
        scene: kind.name().to_owned(),
        scale,
        size: [info.bodies, info.joints, info.loops, nodes, elements, info.networks],
        moving: info.moving,
        frames: done,
        steps,
        steps_per_frame: per,
        capped,
        build_ms,
        frame_ms: [avg_worst(&frame)[0], avg_worst(frame.get(usize::from(warm == 0)..).unwrap_or(&[]))[1]],
        first_ms: first_ms.or_else(|| frame.first().copied()).unwrap_or(0.0),
        network_step_ms: avg_worst(&net),
        world_step_ms: avg_worst(&world),
        hitch_ms: (!hitches.is_empty()).then(|| avg_worst(&hitches)[1]),
        split_ms: split.map(|x| x / n),
        memory_mb: [after_build, resident_mb()],
        status: scene.status(),
        faults: m.faults,
        loop_gap: kn_math::det::max(loop_gap, m.loop_gap),
        folds: m.folds,
        hash: format!("{:016x}", scene.hash()),
        slowest: slowest(&frame, usize::from(warm == 0)),
        each_frame: frame,
        each_step: world,
    }
}

/// The scene's budget lines (plan, section 17.3) for a measure.
#[must_use]
pub fn verdict(kind: Kind, m: &Measure) -> Vec<Line> {
    let b = kind.budget();
    let (what, [avg, worst]) = match b.per {
        Per::Frame => ("frame", m.frame_ms),
        Per::NetworkStep => ("network step", m.network_step_ms),
        Per::WorldStep => ("world step", m.world_step_ms),
    };
    let line = |w: String, value: f64, limit: f64| Line { what: w, value, limit, pass: value <= limit };
    // A budget is met only by a run with no fault: a tree whose motion could not be integrated, or a network solve that
    // failed or did not converge. Scene A faulted at every step from 4.3 s while its 120-frame window read clean (the
    // asweep spike), so the bench runs 600 frames and counts them (round 22).
    let [faults, fails, unconverged, _] = m.faults;
    let count = faults + fails + unconverged;
    let mut out = vec![Line {
        what: "faults".to_owned(),
        value: f64::from(u32::try_from(count).unwrap_or(u32::MAX)),
        limit: 0.0,
        pass: count == 0,
    }];
    out.push(line(format!("{what} average"), avg, b.average));
    if let Some(limit) = b.worst {
        out.push(line(format!("{what} worst"), worst, limit));
    }
    if let Some(limit) = b.hitch {
        let value = if b.every_frame { Some(m.frame_ms[1]) } else { m.hitch_ms };
        if let Some(v) = value {
            let w = if b.every_frame { "every frame" } else { "topology hitch" };
            out.push(line(w.to_owned(), v, limit));
        }
    }
    // The ×100 tier's bar is a frame's, whatever the scene's own budget measures.
    if kind.is_hundredfold(m.scale) && b.per != Per::Frame {
        out.push(line("x100 frame average".to_owned(), m.frame_ms[0], HUNDRED.0));
        out.push(line("x100 every frame".to_owned(), m.frame_ms[1], HUNDRED.1));
    }
    out
}

/// The scene's hash together with everything it saves after `steps` steps on one thread and at the thread pool's width; none where a
/// part of it cannot be written.
#[must_use]
pub fn determinism(kind: Kind, scale: u32, seed: u64, steps: u32) -> [Option<u64>; 2] {
    let run = || {
        let mut scene = build(kind, scale, seed);
        crate::save::advance(scene.as_mut(), steps);
        Some(crate::save::mixed(scene.hash(), &scene.save().ok()?))
    };
    let wide = run();
    [rayon::ThreadPoolBuilder::new().num_threads(1).build().ok().and_then(|pool| pool.install(run)), wide]
}
