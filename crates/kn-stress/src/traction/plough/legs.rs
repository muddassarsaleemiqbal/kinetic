//! The plough's bodies each on its own leg, hung from the beam and held to its work by a bolt, a spring or a ram (`kn_couple_terrain::Leg`;
//! `docs/decisions.md` §982), so that a stone lets one go and the plough goes on.

use kn_couple_terrain::Leg;
use kn_math::{DMat3, DQuat, DVec3};
use kn_physics::{Assembly, BodyId, Part, Pose, Shape, World};
use kn_terrain_tool::Guard;
use kn_units::Kilograms;

use crate::traction::crawler::{body, box_inertia};

/// A body with its leg: its mass, kg (of the 250 kg a furrow that the class weighs), and how far under its pin its point runs, m, for some 0.7 m
/// under the beam (manufacturers' tables for the class).
pub(super) const LEG: f64 = 110.0;
const LONG: f64 = 0.75;
/// The beam on such a plough, m, and how high its middle stands over the ground at work.
pub(super) const BEAM: DVec3 = DVec3::new(5.0, 0.16, 0.16);
pub(super) const HIGH: f64 = 0.70;
/// Its centre from its point, m, forward and up; and the box its mass turns as.
const CENTRE: DVec3 = DVec3::new(-0.2, 0.35, 0.0);
const TURNS: DVec3 = DVec3::new(0.4, 0.7, 0.3);

/// How far its share's edge and its mouldboard are swept back from square across the furrow, toward the side it turns its slice to, rad: general purpose
/// bodies have their edge at some 40 to 45° to the furrow (R. A. Kepner, R. Bainer and E. L. Barger, *Principles of Farm Machinery*, 3rd ed., 1978, ch. 5), so that what
/// meets them slides off to that side.
const SWEPT: f64 = 0.80;

/// What of it meets a stone, from its point: its share, its mouldboard and, behind them on the land's side, its leg.
fn shapes() -> [Part; 3] {
    let (wide, turn) = (0.35, DQuat::from_rotation_y(-SWEPT));
    // A plate `long` up its slope at `steep`, its foot's middle at `from`, and the middle of its top.
    let plate = |[long, thick]: [f64; 2], from: DVec3, steep: f64| {
        let up = turn * DVec3::new(-libm::cos(steep), libm::sin(steep), 0.0) * long;
        let size = DVec3::new(long, thick, wide / libm::cos(SWEPT));
        (Part::new(Shape::cuboid(size), from + up * 0.5).turned(turn * DQuat::from_rotation_z(-steep)), from + up)
    };
    let edge = DVec3::new(-0.5 * wide * libm::tan(SWEPT), 0.0, 0.05);
    let (share, top) = plate([0.15, 0.02], edge, 25f64.to_radians());
    let (board, _) = plate([0.35, 0.012], top, 75f64.to_radians());
    [share, board, Part::new(Shape::cuboid(DVec3::new(0.2, 0.55, 0.1)), DVec3::new(-0.36, 0.475, -0.1))]
}

/// A leg hung on `beam`, whose own centre stands at `centre` in the plough's frame `plough`, with its point at `point` there: its body, where the plough's
/// frame lies in it, and what holds it.
pub(super) fn hang(
    world: &mut World,
    (beam, centre, plough): (BodyId, DVec3, Pose),
    point: DVec3,
    guard: Guard,
    group: u32,
) -> Option<(BodyId, DVec3, Leg)> {
    let middle = point + CENTRE;
    let at = Pose::new(plough.transform_point(middle), plough.rotation);
    let inertia = box_inertia(LEG, TURNS);
    let made = body(world, (LEG, TURNS), inertia, at, group)?;
    let parts = shapes().map(|p| Part { at: p.at - CENTRE, ..p });
    let whole = Assembly {
        parts: kn_physics::Parts::new(parts.to_vec())?,
        mass: Kilograms::new(LEG),
        centre: DVec3::ZERO,
        inertia: DMat3::from_diagonal(DVec3::from_array(inertia)),
    };
    if !world.reshape(made, &whole) {
        return None;
    }
    let pin = point + DVec3::Y * LONG;
    let leg = Leg::new(world, (beam, made), [pin - centre, pin - middle], DVec3::NEG_Z, guard).ok()?;
    Some((made, middle, leg))
}
