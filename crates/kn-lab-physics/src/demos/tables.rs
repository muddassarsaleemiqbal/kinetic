//! Tables that lose their legs: each is one body of five parts, a wooden top and four legs, that collides as each of
//! them. Two stand side by side with a crate on each and a third stands on them. What touches a leg bends it at the top
//! and presses along it (`σ = M c / I + F / A`); past the wood's strength it breaks off there, a body of its own with
//! the motion it had, and the table goes on with what it has left. Balls go through between the legs; throw them.

use kn_math::{DQuat, DVec3};
use kn_physics::{Assembly, BodyDesc, BodyId, BodyLoad, Material, Part, Piece, Pose, Shape};

use crate::look::Look;
use crate::sim::Lab;

/// The top's size and a leg's, m.
const TOP: DVec3 = DVec3::new(1.4, 0.05, 0.8);
const LEG: DVec3 = DVec3::new(0.05, 0.7, 0.05);
/// How far in from the top's edges the legs' middles stand, m.
const IN: f64 = 0.06;

/// A table: its body and what it is still made of, in its axes, the top first.
pub(crate) struct Table {
    body: BodyId,
    parts: Vec<Part>,
}

/// The table's parts, its feet at the origin.
fn parts() -> Vec<Part> {
    let leg = |x: f64, z: f64| {
        Part::new(Shape::cuboid(LEG), DVec3::new(x * (TOP.x / 2.0 - IN), LEG.y / 2.0, z * (TOP.z / 2.0 - IN)))
    };
    let top = Part::new(Shape::cuboid(TOP), DVec3::Y * (LEG.y + TOP.y / 2.0));
    vec![top, leg(1.0, 1.0), leg(1.0, -1.0), leg(-1.0, 1.0), leg(-1.0, -1.0)]
}

/// The parts in wood, as one body.
fn wooden(parts: &[Part]) -> Option<Assembly> {
    Assembly::of(&parts.iter().map(|&p| (p, Material::WOOD)).collect::<Vec<_>>())
}

/// Two tables on the ground, a crate on each, and a third across them.
pub(super) fn tables(lab: &mut Lab, at: DVec3) {
    let height = LEG.y + TOP.y;
    for (x, y, turn) in [(-0.8, 0.0, 0.0), (0.8, 0.0, 0.0), (0.0, height, core::f64::consts::PI)] {
        let turn = DQuat::from_rotation_y(turn);
        table(lab, Pose::new(at + DVec3::new(x, y, 0.0), turn));
    }
    let size = 0.3;
    for x in [-1.25, 1.25] {
        let p = at + DVec3::new(x, height + size / 2.0, 0.0);
        lab.add(BodyDesc::dynamic(Shape::cuboid(DVec3::splat(size)), Material::WOOD, Pose::at(p)), Look::Plain);
    }
}

fn table(lab: &mut Lab, feet: Pose) {
    let Some(made) = wooden(&parts()) else { return };
    let desc = BodyDesc::dynamic(Shape::cuboid(TOP), Material::WOOD, feet);
    let Some(body) = lab.add_parts(&made, &desc) else { return };
    let Some(own) = lab.world.parts(body).map(|p| p.list().to_vec()) else { return };
    lab.readouts.tables.push(Table { body, parts: own });
}

/// The stress in `leg`'s top end, Pa, its table standing at `pose`: from the moment about that end, and the force along the
/// leg, that all of the `loads` that touch it come to. Loads against one another bend it by what is left of them.
fn stress(leg: &Part, pose: &Pose, loads: &[BodyLoad]) -> f64 {
    let on = loads.iter().filter_map(|l| {
        let at = leg.into_part(pose.inverse().transform_point(l.at));
        let near = (at.abs() - LEG / 2.0).max_element() < 0.005;
        let force = (pose.rotation * leg.turn).conjugate() * l.force;
        near.then(|| ((at - DVec3::Y * (LEG.y / 2.0)).cross(force), force.y))
    });
    let (moment, along) = on.fold((DVec3::ZERO, 0.0), |(m, f), (dm, df)| (m + dm, f + df));
    let side = LEG.x;
    (moment.x.abs() + moment.z.abs()) * 6.0 / (side * side * side) + along.abs() / (side * side)
}

/// Breaks off each leg pressed past the wood's strength over the last step: called after each world step.
pub(crate) fn snap(lab: &mut Lab) {
    let mut tables = core::mem::take(&mut lab.readouts.tables);
    let mut loads: Vec<BodyLoad> = Vec::new();
    for t in &mut tables {
        let Some(pose) = lab.world.pose(t.body) else { continue };
        lab.world.body_loads(t.body, &mut loads);
        let past = |leg: &Part| stress(leg, &pose, &loads) > Material::WOOD.ultimate_strength.value();
        let (top, legs) = t.parts.split_at(1.min(t.parts.len()));
        let (gone, left): (Vec<Part>, Vec<Part>) = legs.iter().partition(|l| past(l));
        if gone.is_empty() {
            continue;
        }
        let left: Vec<Part> = top.iter().chain(&left).copied().collect();
        let pieces: Vec<Piece> =
            gone.iter().filter_map(|&g| Some(Piece { made: wooden(&[g])?, joints: Vec::new() })).collect();
        let Some(new) = wooden(&left).and_then(|stays| lab.world.split_body(t.body, &stays, &pieces)) else { continue };
        for (leg, body) in gone.iter().zip(new) {
            let old = Pose::new(leg.at, leg.turn);
            let Some(now) = lab.world.pose(body) else { continue };
            lab.moved.push(((t.body, old), (body, now.inverse().compose(&pose.compose(&old)))));
        }
        t.parts = left;
    }
    lab.readouts.tables = tables;
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::demos::loose::throw;

    fn run(lab: &mut Lab, steps: u32) {
        for _ in 0..steps {
            lab.world.step();
            snap(lab);
        }
    }

    /// A foot's four corners carry a load between them: along the leg, with nothing left to bend it. A push at the foot's
    /// middle bends it by its lever.
    #[test]
    fn a_load_square_on_a_foot_does_not_bend_its_leg() {
        let leg = parts()[1];
        let foot = |x: f64, z: f64| leg.at + DVec3::new(x * LEG.x, -LEG.y, z * LEG.z) / 2.0;
        let load = |at: DVec3, force: DVec3| BodyLoad { at, force, moment: DVec3::ZERO };
        let square =
            [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)].map(|(x, z)| load(foot(x, z), DVec3::Y * 250.0));
        let along = 1000.0 / (LEG.x * LEG.z);
        assert!((stress(&leg, &Pose::IDENTITY, &square) / along - 1.0).abs() < 1e-9);
        let push = [load(foot(0.0, 0.0), DVec3::X * 100.0)];
        let bent = 100.0 * LEG.y * 6.0 / (LEG.x * LEG.x * LEG.x);
        assert!((stress(&leg, &Pose::IDENTITY, &push) / bent - 1.0).abs() < 1e-9);
    }

    /// The tables stand as they are built, whole; a steel ball thrown at a leg breaks it off and goes on, and the drawn
    /// leg goes with its new body from where it stood.
    #[test]
    fn a_ball_breaks_a_leg_and_the_table_falls() {
        let mut lab = Lab::new();
        tables(&mut lab, DVec3::ZERO);
        run(&mut lab, 480);
        assert!(lab.moved.is_empty(), "{:?}", lab.moved);
        let top = lab.readouts.tables[2].body;
        let stood = lab.world.pose(top).unwrap().position.y;
        // At the left table's near left leg.
        let leg = DVec3::new(-0.8 - (TOP.x / 2.0 - IN), 0.35, TOP.z / 2.0 - IN);
        let before = lab.world.pose(lab.readouts.tables[0].body).unwrap();
        throw(&mut lab, leg + DVec3::Z * 1.0, DVec3::NEG_Z);
        run(&mut lab, 24);
        let &((from, old), (body, new)) = lab.moved.first().expect("a leg broke");
        assert_eq!(from, lab.readouts.tables[0].body);
        assert!((before.transform_point(old.position) - leg).length() < 0.01);
        assert!(new.position.length() < 1e-9 && lab.world.pose(body).is_some());
        let gone = lab.moved.iter().filter(|m| m.0.0 == from).count();
        assert_eq!(lab.readouts.tables[0].parts.len(), 5 - gone);
        run(&mut lab, 720);
        let fell = lab.world.pose(top).unwrap().position.y;
        assert!(fell < stood - 0.1, "{fell} from {stood}");
    }
}
