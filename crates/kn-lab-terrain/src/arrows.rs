//! `T`: the forces the ground, the soil's cut and a rig put on each body, as arrows from where they act.

use bevy::prelude::*;
use kn_math::DVec3;
use kn_physics::{BodyId, World};
use kn_shell::{Actor, Before, Leap, Moment, Placed, Stage};

use crate::look::Thing;
use crate::sim::Lab;

/// Forces that act on a body within this of one another are drawn as one, m.
const NEAR: f64 = 0.05;
/// The longest arrow, m, and the share of it under which the scale is made larger again.
const LONGEST: f64 = 2.5;
const LEAST: f64 = 0.3;
/// Of the largest force, what is too small to draw.
const SMALL: f64 = 0.01;
const COLOUR: Color = Color::srgb(0.906, 0.4, 0.141);

/// Whether the forces are drawn, and how many newtons a metre of arrow is.
#[derive(Resource, Default)]
pub(crate) struct Arrows {
    pub(crate) on: bool,
    pub(crate) scale: f64,
}

impl Arrows {
    /// The panel's word on them.
    pub(crate) fn describe(&self) -> String {
        if self.on { format!("T forces, 1 m is {} kN", self.scale / 1e3) } else { "T forces".to_owned() }
    }
}

/// Draws them over what stands in front of them.
pub(crate) fn over(mut store: ResMut<GizmoConfigStore>) {
    store.config_mut::<DefaultGizmoConfigGroup>().0.depth_bias = -1.0;
}

pub(crate) fn draw(
    keys: Res<ButtonInput<KeyCode>>,
    lab: Res<Lab>,
    (stage, moment): (Res<Stage>, Res<Moment>),
    drawn: Query<(&Actor<Thing>, &Placed, &Before, &Leap)>,
    mut arrows: ResMut<Arrows>,
    mut gizmos: Gizmos,
) {
    if keys.just_pressed(KeyCode::KeyT) {
        arrows.on = !arrows.on;
    }
    if !arrows.on || !lab.drawn {
        return;
    }
    let forces = joined(&lab.site.world);
    let most = forces.iter().map(|f| f.2.length()).fold(0.0, f64::max);
    if most <= 0.0 {
        return;
    }
    let long = most / arrows.scale.max(1e-9);
    if !(LEAST * LONGEST..=LONGEST).contains(&long) {
        arrows.scale = scale(most);
    }
    // The force is the last beat's; its body is drawn on the way there.
    let behind = |body: BodyId| {
        let on = drawn.iter().find(|(actor, ..)| [Thing::Body(body), Thing::Part(body, 0)].contains(&actor.0));
        on.map_or(DVec3::ZERO, |(_, now, before, leap)| moment.of(before.0, *now, *leap).position - now.position)
    };
    for (body, at, force) in forces.into_iter().filter(|f| f.2.length() > SMALL * most) {
        let at = at + behind(body);
        gizmos.arrow(stage.point(at), stage.point(at + force / arrows.scale), COLOUR);
    }
}

/// A round number of newtons a metre that draws `most` within [`LONGEST`].
pub(crate) fn scale(most: f64) -> f64 {
    let tenth = libm::exp10(libm::floor(libm::log10(most / LONGEST)));
    [1.0, 2.0, 5.0].map(|k| k * tenth).into_iter().find(|s| most / s <= LONGEST).unwrap_or(10.0 * tenth)
}

/// Each body's forces, those that act at one place added up.
fn joined(world: &World) -> Vec<(BodyId, DVec3, DVec3)> {
    let mut out: Vec<(BodyId, DVec3, DVec3)> = Vec::new();
    for p in world.row_pushes() {
        match out.iter_mut().find(|(b, at, _)| *b == p.body && at.distance(p.point) < NEAR) {
            Some((_, _, force)) => *force += p.force,
            None => out.push((p.body, p.point, p.force)),
        }
    }
    out
}
