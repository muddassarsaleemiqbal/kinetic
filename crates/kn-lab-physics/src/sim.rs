//! The lab's world: the solver stepped at its own fixed rate, each body drawn where the solver puts it, between its
//! last two steps, and the lab reset to bare ground.

use std::time::Instant;

use bevy::prelude::*;
use kn_math::DVec3;
use kn_physics::{Assembly, BodyDesc, BodyId, Material, Pose, Shape, World};

use super::demos::Readouts;
use super::look::{Look, Looks, Visual};
use kn_shell::{OverlayLines, Placed};

/// The lab's state.
#[derive(Resource)]
pub(crate) struct Lab {
    /// The world being simulated.
    pub(super) world: World,
    /// What the HUD reads out.
    pub(super) readouts: Readouts,
    /// Bodies made since the last frame, still to be drawn.
    pub(super) pending: Vec<Visual>,
    /// Drawn parts that went to another body since the last beat: the body and the place in it they had, and have now.
    pub(super) moved: Vec<((BodyId, Pose), (BodyId, Pose))>,
    /// Asked to start again.
    pub(super) reset: bool,
    accumulator: f64,
    /// The last step's wall time, smoothed, in milliseconds (for the overlay only).
    step_ms: f64,
    steps_last_beat: u32,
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
            moved: Vec::new(),
            reset: false,
            accumulator: 0.0,
            step_ms: 0.0,
            steps_last_beat: 0,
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
        self.pending.push(Visual { body, shape: desc.shape, at: Pose::IDENTITY, material: desc.material, look });
        Some(body)
    }

    /// Adds a body made of several parts, as [`Lab::add`]; `like` as `World::add_assembly` takes it.
    pub(super) fn add_parts(&mut self, made: &Assembly, like: &BodyDesc) -> Option<BodyId> {
        let (body, _) = self.world.add_assembly(made, like).ok()?;
        for p in self.world.parts(body)?.list() {
            let at = Pose::new(p.at, p.turn);
            self.pending.push(Visual { body, shape: p.shape, at, material: like.material, look: Look::Plain });
        }
        Some(body)
    }
}

/// A drawn body, or a part of one, and where it sits in it.
#[derive(Component)]
pub(super) struct Drawn(BodyId, Pose);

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
            Drawn(visual.body, visual.at),
            Mesh3d(looks.mesh(&mut meshes, visual.shape, visual.look)),
            MeshMaterial3d(looks.material(&mut materials, &visual)),
            Placed::of(&pose.compose(&visual.at)),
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

/// Steps the solver through a beat, then puts every body where it is.
pub(super) fn step(time: Res<Time>, mut lab: ResMut<Lab>, mut drawn: Query<(&mut Drawn, &mut Placed)>) {
    // What a demo is made of is drawn before it is stepped.
    if lab.since.fresh {
        return;
    }
    let lab = &mut *lab;
    let dt = lab.world.settings().step.value();
    lab.accumulator += time.delta_secs_f64();
    lab.steps_last_beat = 0;
    while lab.accumulator >= dt {
        let start = Instant::now();
        lab.world.step();
        let ms = start.elapsed().as_secs_f64() * 1e3;
        super::demos::feed(lab);
        super::demos::snap(lab);
        super::demos::work(lab);
        lab.step_ms = if lab.step_ms == 0.0 { ms } else { 0.9 * lab.step_ms + 0.1 * ms };
        if lab.world.counts().1 > 0 {
            let since = &mut lab.since;
            since.steps += 1;
            since.total_ms += ms;
            since.worst_ms = kn_math::det::max(since.worst_ms, ms);
        }
        lab.accumulator -= dt;
        lab.steps_last_beat += 1;
    }
    let moved = core::mem::take(&mut lab.moved);
    for (mut d, mut place) in &mut drawn {
        for (was, now) in &moved {
            if (d.0, d.1) == *was {
                (d.0, d.1) = *now;
            }
        }
        if let Some(pose) = lab.world.pose(d.0) {
            let rate = lab.world.velocity(d.0).map_or(DVec3::ZERO, |v| v.1);
            place.set_if_neq(Placed::of(&pose.compose(&d.1)).whirling_about(rate, pose.position));
        }
    }
}

/// Once a picture: the pictures' own times, and the overlay's lines.
pub(super) fn picture(time: Res<Time<Real>>, mut lab: ResMut<Lab>, mut lines: ResMut<OverlayLines>) {
    let ms = time.delta_secs_f64() * 1e3;
    let lab = &mut *lab;
    if lab.since.fresh {
        // The next picture's start says how long the one a demo is made in took.
        lab.since.fresh = false;
        lab.since.spawn_frame_ms = -1.0;
    } else if lab.since.spawn_frame_ms < 0.0 {
        lab.since.spawn_frame_ms = ms;
    }
    lab.since.worst_frame_ms = kn_math::det::max(lab.since.worst_frame_ms, ms);
    let (bodies, awake, contacts) = lab.world.counts();
    let since = lab.since;
    let average = if since.steps > 0 { since.total_ms / f64::from(since.steps) } else { 0.0 };
    lines.0.insert(
        "physics",
        format!(
            "physics {:.2} ms/step x{}\n{bodies} bodies, {awake} awake, {contacts} contacts\nsince spawn: {} settling \
             steps, avg {average:.2} ms, worst {:.2} ms; spawn frame {:.1} ms, worst frame {:.1} ms",
            lab.step_ms,
            lab.steps_last_beat,
            since.steps,
            since.worst_ms,
            kn_math::det::max(since.spawn_frame_ms, 0.0),
            since.worst_frame_ms
        ),
    );
}
