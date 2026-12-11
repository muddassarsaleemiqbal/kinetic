//! The lab's world: four benches in one multibody world stepped at 240 Hz, each bench's networks solved and
//! coupled to its joints every step (`docs/decisions.md`, entry 4: the coupling needs a step this short).

use std::time::Instant;

use bevy::prelude::*;
use kn_math::DVec3;
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
use kn_units::Seconds;

use super::kit::{Cues, Flow, Gauge, Kit, Prop, Wire};
use super::scenes;
use kn_couple::{self as port, Line};
use kn_shell::OverlayLines;

/// The coupling step.
pub(super) const DT: f64 = 1.0 / 240.0;
/// The most steps one frame may run to catch up; past that the lab runs slower than real time.
const MAX_CATCH_UP: u32 = 10;

/// A bench: its networks, the joints they drive, and what it shows.
pub(super) trait Bench: Send + Sync {
    /// Its name.
    fn title(&self) -> &'static str;
    /// Its keys, one per line.
    fn help(&self) -> &'static str;
    /// Where the camera stands to see it: back from its centre, up, and across to the right (camera and aim
    /// together, so the panel at the top right does not cover the bench's right end), in metres.
    fn view(&self) -> (f32, f32, f32) {
        (2.6, 1.8, 0.0)
    }
    /// A key went down.
    fn key(&mut self, key: KeyCode);
    /// A key is held (for a valve lever).
    fn held(&mut self, _keys: &ButtonInput<KeyCode>) {}
    /// Before the world's step: senses its ports, solves, and adds its drive lines.
    fn before(&mut self, world: &World, lines: &mut Vec<Line>);
    /// After the world's step: settles its ports and commits.
    fn after(&mut self, world: &World);
    /// What each of its conductors shows, in the order they were built.
    fn flows(&self, out: &mut [Flow]);
    /// What its props and gauges show.
    fn cues(&self, world: &World, cues: &mut Cues);
    /// The reading for a probe.
    fn read(&self, world: &World, probe: u16) -> String;
    /// Its panel of readouts.
    fn panel(&self, world: &World, out: &mut String);
    /// Its networks' solve time per step, ms, smoothed.
    fn solve_ms(&self) -> f64;
}

/// A bench placed in the world, with what is drawn of it.
pub(super) struct Placed {
    /// The bench.
    pub(super) bench: Box<dyn Bench>,
    /// Where it stands.
    pub(super) centre: DVec3,
    /// Its props.
    pub(super) props: Vec<Prop>,
    /// Its conductors.
    pub(super) wires: Vec<Wire>,
    /// Its gauges.
    pub(super) gauges: Vec<Gauge>,
    /// Each conductor's flow, from the last step.
    pub(super) flows: Vec<Flow>,
    /// Each conductor's pattern travel since the start, m: its flow speed integrated over simulated time.
    pub(super) travel: Vec<f64>,
    /// What its props and gauges show.
    pub(super) cues: Cues,
}

/// The lab's state.
#[derive(Resource)]
pub(crate) struct Lab {
    /// The world.
    pub(super) world: World,
    /// The benches.
    pub(super) benches: Vec<Placed>,
    /// The flow view is on.
    pub(super) flow_view: bool,
    /// Asked to start again.
    pub(super) reset: bool,
    /// Simulated time, s.
    pub(super) time: f64,
    /// Counts resets, so the drawing knows to start again.
    pub(super) generation: u32,
    accumulator: f64,
    lines: Vec<Line>,
    world_ms: f64,
    steps_last_frame: u32,
}

impl Lab {
    /// The lab with its four benches.
    pub(super) fn new() -> Self {
        let settings = Settings { step: Seconds::new(DT), substeps: 1, ..Settings::default() };
        let mut world = World::new(settings);
        let ground = Shape::cuboid(DVec3::new(200.0, 1.0, 200.0));
        // The ground is within every real-world range: nothing to refuse.
        let _ = world.add_body(&BodyDesc::fixed(ground, Material::CONCRETE, Pose::at(DVec3::new(0.0, -0.5, 0.0))));
        let mut benches = Vec::new();
        for (n, build) in scenes::ALL.iter().enumerate() {
            let centre = DVec3::new(scenes::SPACING * (f64::from(u8::try_from(n).unwrap_or(0)) - 1.5), 0.0, 0.0);
            let mut kit = Kit::new(&mut world, centre);
            let Some(bench) = build(&mut kit) else { continue };
            let Kit { props, wires, gauges, .. } = kit;
            let count = wires.len();
            benches.push(Placed {
                bench,
                centre,
                props,
                wires,
                gauges,
                flows: vec![Flow::default(); count],
                travel: vec![0.0; count],
                cues: Cues::default(),
            });
        }
        Self {
            world,
            benches,
            flow_view: false,
            reset: false,
            time: 0.0,
            generation: 0,
            accumulator: 0.0,
            lines: Vec::new(),
            world_ms: 0.0,
            steps_last_frame: 0,
        }
    }

    /// One coupled step: every bench solves, the world steps under their drives, every bench commits.
    fn step(&mut self) {
        self.lines.clear();
        for b in &mut self.benches {
            b.bench.before(&self.world, &mut self.lines);
        }
        port::apply(&mut self.world, &self.lines);
        let start = Instant::now();
        self.world.step();
        let ms = start.elapsed().as_secs_f64() * 1e3;
        self.world_ms = if self.world_ms == 0.0 { ms } else { 0.95 * self.world_ms + 0.05 * ms };
        for b in &mut self.benches {
            b.bench.after(&self.world);
            b.bench.flows(&mut b.flows);
            for (travel, flow) in b.travel.iter_mut().zip(&b.flows) {
                *travel += flow.speed * DT;
            }
        }
        self.time += DT;
    }

    /// The bench nearest a point.
    pub(super) fn nearest(&self, p: DVec3) -> Option<usize> {
        let mut best: Option<(usize, f64)> = None;
        for (n, b) in self.benches.iter().enumerate() {
            let d = (b.centre - p).length();
            if best.is_none_or(|(_, bd)| d < bd) {
                best = Some((n, d));
            }
        }
        best.map(|(n, _)| n)
    }
}

/// Steps the lab as many times as real time asks, then reads every bench's cues.
pub(super) fn step(time: Res<Time>, mut lab: ResMut<Lab>, mut lines: ResMut<OverlayLines>) {
    lab.accumulator += f64::from(time.delta_secs());
    let mut steps = 0;
    while lab.accumulator >= DT {
        if steps == MAX_CATCH_UP {
            lab.accumulator = 0.0;
            break;
        }
        lab.step();
        lab.accumulator -= DT;
        steps += 1;
    }
    lab.steps_last_frame = steps;
    let lab = &mut *lab;
    let mut solve = String::new();
    let mut total = 0.0;
    for b in &mut lab.benches {
        b.bench.cues(&lab.world, &mut b.cues);
        let ms = b.bench.solve_ms();
        total += ms;
        solve.push_str(&format!(" {} {:.3}", b.bench.title(), ms));
    }
    lines.0.insert(
        "networks",
        format!(
            "networks {total:.3} ms/step:{solve}\nmultibody {:.3} ms/step, {} steps this frame at 240 Hz",
            lab.world_ms, lab.steps_last_frame
        ),
    );
}

/// Starts again when asked.
pub(super) fn reset(mut lab: ResMut<Lab>) {
    if lab.reset {
        let (flow_view, generation) = (lab.flow_view, lab.generation + 1);
        *lab = Lab::new();
        lab.flow_view = flow_view;
        lab.generation = generation;
    }
}
