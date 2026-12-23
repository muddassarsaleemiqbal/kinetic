//! Bench 9's articulated hauler (`PLAN.md` §14.2), drawn as [`kn_shell::works::hauler`] has it. Its rams are drawn as the bodies they are (`look`); everything else stands where
//! the solver has its bodies and turns as its shafts do.

use bevy::prelude::*;
use kn_physics::{BodyId, Shape, World};
use kn_shell::works::hauler::{Hauler, Tray};
use kn_shell::works::{Held, Spin};
use kn_shell::{Cast, Dress, Leap};
use kn_stress::traction::bench::haul::{Haul, Parts};

use crate::sim::{Lab, Rig};

/// A piece of the truck, by its place in the list.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub(crate) struct Piece(usize);

/// The bodies drawn here and not by their shapes.
pub(crate) fn own(rig: &Rig) -> Vec<BodyId> {
    let Rig::Haul(rig) = rig else { return Vec::new() };
    let Some(p) = rig.parts() else { return Vec::new() };
    let frames = [p.front, p.rear, p.yoke, p.helm];
    frames.into_iter().chain(p.bed.map(|b| b.body)).chain(p.links).chain(p.wheels).chain(p.shafts).collect()
}

fn held(world: &World, body: BodyId) -> Option<Held> {
    Some(Held { pose: world.pose(body)?, whirl: world.velocity(body)?.1 })
}

/// The truck as its bodies stand and its shafts turn.
fn whole(rig: &Haul, p: &Parts) -> Option<Hauler> {
    let world = rig.world();
    let half = |body: BodyId| match world.shape(body) {
        Some(Shape::Box { half_extents }) => Some(half_extents),
        _ => None,
    };
    let held = |body: BodyId| held(world, body);
    let tray = p.bed.and_then(|t| Some(Tray { on: held(t.body)?, edge: t.edge, size: t.size, load: t.load }));
    Some(Hauler {
        frames: [held(p.front)?, held(p.rear)?, held(p.yoke)?, held(p.helm)?],
        links: p.links.iter().filter_map(|&b| Some((held(b)?, half(b)?))).collect(),
        wheels: p.wheels.iter().filter_map(|&b| half(b).and_then(|h| Some((held(b)?, [h.x, 2.0 * h.z])))).collect(),
        turns: rig.panel().turns.map(|(angle, rate)| Spin { angle, rate }),
        tray,
    })
}

/// Draws the bench's truck.
pub(crate) fn show(lab: Res<Lab>, clock: Res<Time<Virtual>>, mut cast: Cast<Piece>) {
    let bits = match &lab.rig {
        Rig::Haul(rig) if lab.drawn => {
            rig.parts().and_then(|p| whole(rig, &p)).map(|truck| truck.bits(clock.relative_speed_f64()))
        }
        _ => None,
    };
    let parts = bits.unwrap_or_default().into_iter().enumerate().map(|(k, b)| (Piece(k), b.at, (b.shape, b.paint)));
    cast.show(parts, |(shape, paint), wardrobe| {
        let mesh = wardrobe.shape(shape);
        Some(Dress { mesh, paint: wardrobe.paint(paint), mark: None, leap: Leap::default() })
    });
}
