//! What drives past is drawn evenly, however uneven the pictures (roadmap 1.44).

use core::time::Duration;

use bevy::input::InputPlugin;
use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use kn_math::{DQuat, DVec3};

use super::{BEAT, Leap, MOST, Pace};
use crate::camera::Flyer;
use crate::{LabPlugin, OverlayLines, Placed, Steady};

/// 100 km/h, m/s.
const SPEED: f64 = 100.0 / 3.6;

/// A truck, and the camera carried with it.
#[derive(Component)]
struct Truck;

fn drive(mut trucks: Query<&mut Placed, With<Truck>>, mut camera: Query<&mut Flyer>) {
    let way = DVec3::X * SPEED * BEAT.as_secs_f64();
    for mut t in &mut trucks {
        t.position += way;
    }
    for mut f in &mut camera {
        f.carry(way);
    }
}

fn road() -> (App, Entity, Entity) {
    let mut app = App::new();
    app.add_plugins((MinimalPlugins, InputPlugin, LabPlugin))
        .init_resource::<OverlayLines>()
        .add_systems(FixedUpdate, drive);
    // However busy the machine that runs the test is.
    app.insert_resource(Steady(true));
    let truck = app.world_mut().spawn((Truck, Placed::at(DVec3::ZERO))).id();
    let camera = app.world_mut().spawn((Flyer::default(), Transform::default())).id();
    (app, truck, camera)
}

/// Goes on by `ms` and says where the truck and the camera are drawn, m along the road.
fn picture(app: &mut App, (truck, camera): (Entity, Entity), ms: f64) -> [f64; 2] {
    app.insert_resource(TimeUpdateStrategy::ManualDuration(Duration::from_secs_f64(ms / 1e3)));
    app.update();
    [truck, camera].map(|e| f64::from(app.world().get::<Transform>(e).unwrap().translation.x))
}

#[test]
fn a_truck_at_100_km_h_moves_evenly_at_any_rate_of_pictures() {
    // 60 a second, 120, 144, 40, and one that comes and goes as a busy machine's do.
    let uneven = [16.7, 9.0, 24.0, 17.1, 33.0, 8.4, 16.6, 41.0, 12.0];
    for rate in [&[1e3 / 60.0][..], &[1e3 / 120.0], &[1e3 / 144.0], &[25.0], &uneven] {
        let (mut app, truck, camera) = road();
        let mut last: Option<f64> = None;
        for (k, ms) in rate.iter().cycle().take(200).enumerate() {
            let [at, eye] = picture(&mut app, (truck, camera), *ms);
            // The first beats have none before them to be blended with.
            if let Some(last) = last.filter(|_| k > 12) {
                let went = SPEED * ms / 1e3;
                assert!((at - last - went).abs() < 1e-4, "picture {k} of {ms} ms: {} m, not {went} m", at - last);
                assert!((at - eye).abs() < 1e-4, "picture {k}: the truck is {} m from its place in the view", at - eye);
            }
            last = Some(at);
        }
    }
}

#[test]
fn one_beat_the_machine_was_busy_in_does_not_slow_the_scene_but_a_heavy_scene_is_drawn_after_each() {
    let [quick, slow] = [2, 40].map(Duration::from_millis);
    let mut pace = Pace::default();
    for k in 0..40 {
        pace.note(if k % 8 == 3 { slow } else { quick });
        assert_eq!(pace.fits(), MOST, "beat {k}");
    }
    for _ in 0..8 {
        pace.note(slow);
    }
    assert_eq!(pace.fits(), 1);
}

#[test]
fn held_nothing_moves_and_a_thing_put_elsewhere_is_there_at_once() {
    let (mut app, truck, camera) = road();
    for _ in 0..20 {
        picture(&mut app, (truck, camera), 11.0);
    }
    app.world_mut().resource_mut::<Time<Virtual>>().pause();
    let [at, _] = picture(&mut app, (truck, camera), 11.0);
    for _ in 0..5 {
        assert_eq!(picture(&mut app, (truck, camera), 11.0)[0].to_bits(), at.to_bits());
    }
    app.world_mut().resource_mut::<Time<Virtual>>().unpause();
    // A mark on a belt that goes round again: on its way it is blended, sent back it is not.
    app.world_mut().entity_mut(truck).insert(Leap(1.0));
    app.world_mut().get_mut::<Placed>(truck).unwrap().position = DVec3::X * 200.0;
    let [at, _] = picture(&mut app, (truck, camera), 11.0);
    assert!(at >= 200.0, "{at}");
}

/// A shaft at 2,100 rpm on a thing that moves, and a blade on it.
#[derive(Component)]
struct Shaft(f64);

const RATE: f64 = 2100.0 * core::f64::consts::TAU / 60.0;

fn spin(mut shafts: Query<(&mut Shaft, &mut Placed)>) {
    for (mut s, mut p) in &mut shafts {
        s.0 += RATE * BEAT.as_secs_f64();
        let hub = DVec3::X * SPEED * s.0 / RATE;
        let turn = DQuat::from_rotation_z(s.0);
        *p = Placed::at(hub + turn * DVec3::X).turned(turn).whirling_about(DVec3::Z * RATE, hub);
    }
}

fn press(app: &mut App, key: KeyCode) {
    let mut keys = app.world_mut().resource_mut::<ButtonInput<KeyCode>>();
    keys.release(key);
    keys.clear();
    keys.press(key);
}

/// Slowed 32 times, a shaft at 2,100 rpm turns its true way by the 6.6° a picture that its speed gives, though it goes
/// 210° between two beats, 150° back by the shorter way, and a blade's middle goes round its hub, not across it.
#[test]
fn slowed_a_fast_shaft_turns_the_way_it_turns() {
    let mut app = App::new();
    app.add_plugins((MinimalPlugins, LabPlugin)).init_resource::<OverlayLines>().add_systems(FixedUpdate, spin);
    app.init_resource::<ButtonInput<KeyCode>>().insert_resource(Steady(true));
    app.insert_resource(TimeUpdateStrategy::ManualDuration(BEAT));
    let shaft = app.world_mut().spawn((Shaft(0.0), Placed::at(DVec3::X))).id();
    app.world_mut().spawn((Flyer::default(), Transform::default()));
    for _ in 0..7 {
        press(&mut app, KeyCode::Comma);
        app.update();
    }
    let speed = app.world().resource::<Time<Virtual>>().relative_speed_f64();
    assert!((speed - 1.0 / 32.0).abs() < 1e-12, "{speed}");
    app.world_mut().resource_mut::<ButtonInput<KeyCode>>().clear();
    let mut last: Option<(Vec3, Quat)> = None;
    for k in 0..300 {
        app.update();
        let t = *app.world().get::<Transform>(shaft).unwrap();
        let hub = t.translation - t.rotation * Vec3::X;
        if let Some((was, turn)) = last.filter(|_| k > 70) {
            let (axis, angle) = (t.rotation * turn.inverse()).to_axis_angle();
            let want = RATE * BEAT.as_secs_f64() / 32.0;
            let angle = f64::from(angle * axis.z.signum());
            assert!((angle - want).abs() < 1e-3, "picture {k}: {angle} rad, not {want}");
            let went = f64::from(hub.x - was.x);
            assert!((went - SPEED * BEAT.as_secs_f64() / 32.0).abs() < 1e-3 && hub.y.abs() < 1e-3, "{k}: {hub}");
        }
        last = Some((hub, t.rotation));
    }
}

/// Held, `.` lets one beat go by and no more; running, it brings the clock back to real time and no faster.
#[test]
fn held_the_world_goes_on_a_beat_at_a_time() {
    let mut app = App::new();
    app.add_plugins((MinimalPlugins, LabPlugin)).init_resource::<OverlayLines>().add_systems(FixedUpdate, spin);
    app.init_resource::<ButtonInput<KeyCode>>().insert_resource(Steady(true));
    app.insert_resource(TimeUpdateStrategy::ManualDuration(BEAT));
    let shaft = app.world_mut().spawn((Shaft(0.0), Placed::at(DVec3::X))).id();
    let beats = |app: &App| app.world().get::<Shaft>(shaft).unwrap().0 / (RATE * BEAT.as_secs_f64());
    app.update();
    press(&mut app, KeyCode::Space);
    app.update();
    let held = beats(&app);
    for n in 1..4 {
        press(&mut app, KeyCode::Period);
        app.update();
        app.world_mut().resource_mut::<ButtonInput<KeyCode>>().clear();
        app.update();
        assert!((beats(&app) - held - f64::from(n)).abs() < 1e-9, "{} beats after {n}", beats(&app) - held);
    }
    press(&mut app, KeyCode::Space);
    app.update();
    press(&mut app, KeyCode::Period);
    app.update();
    assert_eq!(app.world().resource::<Time<Virtual>>().relative_speed_f64(), 1.0);
}
