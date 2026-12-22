//! The lab's world: the solver stepped at its own fixed rate, each body drawn where the solver puts it, between its
//! last two steps, and the lab reset to bare ground.

use std::time::Instant;

use bevy::prelude::*;
use kn_math::DVec3;
use kn_physics::{BodyDesc, BodyId, Material, Pose, Shape, World};

use super::demos::Readouts;
use super::look::{Look, Looks, Visual};
use kn_shell::{OverlayLines, Placed, Steady};

/// The most steps one frame may run to catch up, a fifteenth of a second at the core's 240 Hz (four steps at its old 60
/// Hz); past that the lab runs slower than real time rather than falling ever further behind.
const MAX_CATCH_UP: u32 = 16;
/// The wall time (ms) a frame's steps may take before it stops stepping and the lab runs slower than real time: a
/// frame at 30 fps has 33 ms, and drawing takes the rest. Catching up four steps of a settling 10,000-crate pile
/// after its spawn frame made one frame of 70 ms, which left the next ones behind in turn.
const STEP_BUDGET_MS: f64 = 12.0;

/// The lab's state.
#[derive(Resource)]
pub(crate) struct Lab {
    /// The world being simulated.
    pub(super) world: World,
    /// What the HUD reads out.
    pub(super) readouts: Readouts,
    /// Bodies made since the last frame, still to be drawn.
    pub(super) pending: Vec<Visual>,
    /// Asked to start again.
    pub(super) reset: bool,
    accumulator: f64,
    /// The last step's wall time, smoothed, in milliseconds (for the overlay only).
    step_ms: f64,
    steps_last_frame: u32,
    /// Step and frame times since the last demo was made (for the overlay only).
    since: Since,
}

/// Wall times since a demo was made, for the overlay: the steps with something awake (the settling) and the
/// frames.
#[derive(Clone, Copy, Debug, Default)]
struct Since {
    steps: u32,
    total_ms: f64,
    worst_ms: f64,
    worst_frame_ms: f64,
    /// The frame the demo was made in, as the next frame's start reads it (0 until then).
    spawn_frame_ms: f64,
    /// The demo was made this frame: it is drawn but not stepped until the next.
    fresh: bool,
}

impl Lab {
    /// A lab with bare ground.
    pub(super) fn new() -> Self {
        let mut lab = Self {
            world: World::default(),
            readouts: Readouts::default(),
            pending: Vec::new(),
            reset: false,
            accumulator: 0.0,
            step_ms: 0.0,
            steps_last_frame: 0,
            since: Since::default(),
        };
        lab.ground();
        lab
    }

    /// The ground: a 200 m slab of concrete whose top is at y = 0.
    fn ground(&mut self) {
        let shape = Shape::cuboid(DVec3::new(200.0, 1.0, 200.0));
        self.add(BodyDesc::fixed(shape, Material::CONCRETE, Pose::at(DVec3::new(0.0, -0.5, 0.0))), Look::Plain);
    }

    /// Starts the overlay's step and frame times afresh, as a demo is made.
    pub(super) fn spawned(&mut self) {
        self.since = Since { fresh: true, ..Since::default() };
    }

    /// Adds a body and queues it to be drawn; none if the core refuses it (outside `kn_physics::limits`).
    pub(super) fn add(&mut self, desc: BodyDesc, look: Look) -> Option<BodyId> {
        let body = self.world.add_body(&desc).ok()?;
        self.pending.push(Visual { body, shape: desc.shape, material: desc.material, look });
        Some(body)
    }
}

/// A drawn body: where the solver had it at the last two steps.
#[derive(Component)]
pub(super) struct Drawn {
    body: BodyId,
    before: Pose,
    now: Pose,
}

/// The sun, and a sky to see the world against.
pub(super) fn spawn_light(mut commands: Commands) {
    commands.insert_resource(ClearColor(Color::srgb(0.55, 0.68, 0.82)));
    commands.spawn((
        DirectionalLight { illuminance: 18_000.0, shadow_maps_enabled: true, ..default() },
        Transform::from_xyz(8.0, 14.0, 5.0).looking_at(Vec3::ZERO, Vec3::Y),
    ));
}

/// Gives each new body its mesh.
pub(super) fn draw_new(
    mut commands: Commands,
    mut lab: ResMut<Lab>,
    mut looks: ResMut<Looks>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    for visual in core::mem::take(&mut lab.pending) {
        let pose = lab.world.pose(visual.body).unwrap_or(Pose::IDENTITY);
        let mut body = commands.spawn((
            Drawn { body: visual.body, before: pose, now: pose },
            Mesh3d(looks.mesh(&mut meshes, visual.shape, visual.look)),
            MeshMaterial3d(looks.material(&mut materials, &visual)),
            between(&pose, &pose, 0.0),
        ));
        if let Look::Gear(spec) = visual.look {
            let (mesh, paint) = looks.mark(&mut meshes, &mut materials, &spec);
            body.with_child((Mesh3d(mesh), MeshMaterial3d(paint)));
        }
    }
}

/// Starts again with bare ground when asked.
pub(super) fn reset(mut commands: Commands, mut lab: ResMut<Lab>, drawn: Query<Entity, With<Drawn>>) {
    if !lab.reset {
        return;
    }
    for entity in &drawn {
        commands.entity(entity).despawn();
    }
    *lab = Lab::new();
}

/// Steps the solver as many times as real time asks, then draws every body between its last two steps.
pub(super) fn step(
    (time, steady): (Res<Time>, Res<Steady>),
    mut lab: ResMut<Lab>,
    mut lines: ResMut<OverlayLines>,
    mut drawn: Query<(&mut Drawn, &mut Placed)>,
) {
    let dt = lab.world.settings().step.value();
    let frame_ms = f64::from(time.delta_secs()) * 1e3;
    if lab.since.fresh {
        // The frame a demo is made in adds its bodies and draws them; the first step waits for the next frame, and
        // that frame's long start is not caught up.
        lab.since.fresh = false;
        lab.since.spawn_frame_ms = -1.0;
        lab.accumulator = 0.0;
    } else if lab.since.spawn_frame_ms < 0.0 {
        lab.since.spawn_frame_ms = frame_ms;
        lab.accumulator = dt;
    } else {
        lab.accumulator += frame_ms / 1e3;
    }
    let mut steps = 0;
    let mut spent = 0.0;
    while lab.accumulator >= dt && lab.since.spawn_frame_ms >= 0.0 {
        if !steady.0 && (steps == MAX_CATCH_UP || spent >= STEP_BUDGET_MS) {
            lab.accumulator = 0.0;
            break;
        }
        let lab = &mut *lab;
        let start = Instant::now();
        lab.world.step();
        let ms = start.elapsed().as_secs_f64() * 1e3;
        super::demos::feed(lab);
        spent += ms;
        lab.step_ms = if lab.step_ms == 0.0 { ms } else { 0.9 * lab.step_ms + 0.1 * ms };
        if lab.world.counts().1 > 0 {
            let since = &mut lab.since;
            since.steps += 1;
            since.total_ms += ms;
            since.worst_ms = kn_math::det::max(since.worst_ms, ms);
        }
        lab.accumulator -= dt;
        steps += 1;
        for (mut d, _) in &mut drawn {
            d.before = d.now;
            d.now = lab.world.pose(d.body).unwrap_or(d.now);
        }
    }
    lab.steps_last_frame = steps;
    lab.since.worst_frame_ms = kn_math::det::max(lab.since.worst_frame_ms, frame_ms);
    let alpha = lab.accumulator / dt;
    for (d, mut t) in &mut drawn {
        *t = between(&d.before, &d.now, alpha);
    }
    let (bodies, awake, contacts) = lab.world.counts();
    let since = lab.since;
    let average = if since.steps > 0 { since.total_ms / f64::from(since.steps) } else { 0.0 };
    lines.0.insert(
        "physics",
        format!(
            "physics {:.2} ms/step x{}\n{bodies} bodies, {awake} awake, {contacts} contacts\nsince spawn: {} settling \
             steps, avg {average:.2} ms, worst {:.2} ms; spawn frame {:.1} ms, worst frame {:.1} ms",
            lab.step_ms,
            lab.steps_last_frame,
            since.steps,
            since.worst_ms,
            kn_math::det::max(since.spawn_frame_ms, 0.0),
            since.worst_frame_ms
        ),
    );
}

/// A pose between two steps, for drawing.
fn between(before: &Pose, now: &Pose, alpha: f64) -> Placed {
    let position = before.position.lerp(now.position, alpha);
    let rotation = before.rotation.slerp(now.rotation, alpha);
    Placed::at(position).turned(rotation)
}
