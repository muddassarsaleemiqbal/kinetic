//! The HUD: each boom's root stress, each break demo's state, and each gear shaft's speed and torque, all read
//! from the solver.

use core::fmt::Write as _;

use bevy::prelude::*;
use bevy::text::FontSize;
use kn_physics::{Effort, JointId, World};

use super::demos::{Feeder, Train, motor_torque, speed};
use super::sim::Lab;

/// The readout panel.
#[derive(Component)]
pub(super) struct Hud;

pub(super) fn spawn(mut commands: Commands) {
    commands.spawn((
        Hud,
        Text::new(""),
        TextFont { font_size: FontSize::Px(14.0), ..default() },
        TextColor(Color::srgb(0.95, 0.95, 0.9)),
        BackgroundColor(Color::srgba(0.0, 0.0, 0.0, 0.55)),
        Node {
            position_type: PositionType::Absolute,
            // Under the frame's readings, which reach across a narrow window.
            top: px(140.0),
            right: px(8.0),
            padding: UiRect::all(px(6.0)),
            ..default()
        },
    ));
}

/// Rewrites the panel from the solver's values.
pub(super) fn refresh(lab: Res<Lab>, mut hud: Query<(&mut Text, &mut Visibility), With<Hud>>) {
    let mut out = String::new();
    for (n, &joint) in lab.readouts.booms.iter().enumerate() {
        boom(&mut out, &lab.world, n + 1, joint, "Boom");
    }
    for (n, &joint) in lab.readouts.breakers.iter().enumerate() {
        boom(&mut out, &lab.world, n + 1, joint, "Break beam");
    }
    for (n, f) in lab.readouts.feeders.iter().enumerate() {
        boom(&mut out, &lab.world, n + 1, f.root, "Boom to failure");
        if let Some(bent) = lab.world.joint_bend(f.root).filter(|b| b.work > 0.0) {
            let (turn, last) = (bent.turn.length().to_degrees(), bent.rupture().value().to_degrees());
            let now = if lab.world.is_yielding(f.root) { ", bending now" } else { "" };
            let _ = writeln!(out, "  bent {turn:.1} deg for good of the {last:.1} it tears at{now}");
        }
        let kg = f64::from(f.dropped) * Feeder::block_kg();
        let _ = writeln!(out, "  {} blocks dropped into the hopper, {kg:.0} kg", f.dropped);
    }
    for (n, yard) in lab.readouts.yards.iter().enumerate() {
        let _ = writeln!(out, "Fifth wheel {}: {}", n + 1, yard.words());
    }
    for (n, train) in lab.readouts.trains.iter().enumerate() {
        gears(&mut out, &lab.world, n + 1, train);
    }
    for (mut text, mut visibility) in &mut hud {
        *visibility = if out.is_empty() { Visibility::Hidden } else { Visibility::Inherited };
        text.0 = kn_shell::text::ascii(&out);
    }
}

/// A member's root stress, in megapascals, against its yield.
fn boom(out: &mut String, world: &World, n: usize, joint: JointId, name: &str) {
    if world.is_broken(joint) {
        let _ = writeln!(out, "{name} {n}: BROKEN at the root");
        return;
    }
    let Some(s) = world.joint_stress(joint) else { return };
    let _ = writeln!(
        out,
        "{name} {n} root: bending {:.1} MPa, axial {:.2} MPa, torsion {:.2} MPa\n  von Mises {:.1} MPa = {:.0} % of ultimate strength{}",
        s.bending.value() / 1e6,
        s.axial.value() / 1e6,
        s.torsion.value() / 1e6,
        s.von_mises.value() / 1e6,
        s.utilisation * 100.0,
        if s.yielded { "  YIELDED" } else { "" },
    );
}

/// A shaft's speed in rpm.
fn rpm(world: &World, joint: JointId) -> f64 {
    speed(world, joint) * 60.0 / core::f64::consts::TAU
}

/// Each shaft's speed and the torque it carries: the motor's on the input, the mesh's on the others.
fn gears(out: &mut String, world: &World, n: usize, train: &Train) {
    let _ = writeln!(out, "Gear train {n}: module 10 mm, 17:51 x 3 = 27:1");
    let _ = writeln!(
        out,
        "  input  S0 {:8.2} rpm {:8.1} N m (motor)",
        rpm(world, train.shafts[0]),
        motor_torque(world, train).value()
    );
    for (k, (&shaft, &mesh)) in train.shafts.iter().skip(1).zip(&train.meshes).enumerate() {
        let torque = match world.coupling_effort(mesh, shaft) {
            Some(Effort::Torque(t)) => t.value(),
            _ => 0.0,
        };
        let name = if k == 2 { "output" } else { "shaft " };
        let _ = writeln!(out, "  {name} S{} {:8.2} rpm {:8.1} N m", k + 1, rpm(world, shaft), torque);
    }
    let (w_in, w_out) = (speed(world, train.shafts[0]), speed(world, train.shafts[3]));
    if w_in.abs() > 1e-6 {
        let _ = writeln!(out, "  output/input {:+.5} (ideal {:+.5})", w_out / w_in, -1.0 / 27.0);
    }
    let _ = writeln!(out, "  brake {:.0} N m on the output", train.brake.value());
}
