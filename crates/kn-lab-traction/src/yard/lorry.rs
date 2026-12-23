//! Bench 8's tipper as it is seen: its frame, its cab, the ram that puts its bed up, tube by tube, and the load that lies in that.

use bevy::prelude::Vec3;
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyId, Shape};
use kn_shell::works::{Held, IRON, STEEL, VEIL, Works, across, rod};
use kn_shell::{Paint, Placed};
use kn_stress::traction::bench::car::{Ram, Tipper};

use super::{Wheel, axle, held};
use crate::look::matt;

const CAB: Paint = matt([38, 92, 150]);
const GLASS: Paint = Paint { rgb: [150, 178, 190], metal: true };
const RIM: Paint = matt([214, 214, 208]);
/// Dry sand and wet clay.
const SAND: Paint = matt([214, 186, 128]);
const CLAY: Paint = matt([140, 92, 62]);

/// The bodies drawn here.
pub(super) fn own(t: &Tipper) -> Vec<BodyId> {
    core::iter::once(t.seen().frame).chain(t.wheels().into_iter().map(|w| w.0)).collect()
}

/// The lorry, its bed's plates left to be drawn as the parts they are.
pub(super) fn draw(t: &Tipper, works: &mut Works) -> Option<()> {
    let (seen, world) = (t.seen(), t.world());
    let on = held(world, seen.frame)?;
    // From here on everything is measured from its hinge along it and from the ground up.
    let foot = DVec3::new(seen.hinge.x, -seen.stands, 0.0);
    let mut block = |size: [f64; 3], [x, y, z]: [f64; 3], paint: Paint| {
        works.block(&on, size, (foot + DVec3::new(x, y, z)).to_array(), paint);
    };
    for z in [-0.42, 0.42] {
        block([7.5, 0.26, 0.08], [3.65, 0.86, z], IRON);
    }
    for x in [0.15, 1.6, 3.2, 4.8, 7.2] {
        block([0.1, 0.2, 0.78], [x, 0.86, 0.0], IRON);
    }
    // The cab over its front wheels: its floor and front, its posts with the glass between, its roof, its seats and its bumper.
    let (back, front, top) = (5.45, 7.35, 2.75);
    block([front - back, 0.12, 2.3], [0.5 * (back + front), 1.2, 0.0], CAB);
    block([0.08, 0.75, 2.26], [front - 0.06, 1.6, 0.0], CAB);
    block([0.08, top - 1.3, 2.26], [back + 0.06, 0.5 * (top + 1.24), 0.0], CAB);
    block([front - back + 0.04, 0.08, 2.34], [0.5 * (back + front), top, 0.0], CAB);
    block([0.03, 0.72, 2.0], [front - 0.08, 2.34, 0.0], GLASS);
    for z in [-1.11, 1.11] {
        block([0.08, 0.8, 0.07], [front - 0.09, 2.34, z], CAB);
        block([front - back - 0.15, 0.62, 0.05], [0.5 * (back + front), 1.55, z], CAB);
        block([0.5, 0.6, 0.5], [back + 0.55, 1.5, 0.5 * z], VEIL);
    }
    block([0.18, 0.24, 2.3], [front + 0.12, 0.82, 0.0], VEIL);
    // Its fuel tank on its side, and the shaft from the gearbox to its rear axle, which stands.
    let at = |x: f64, y: f64, z: f64, turn: DQuat| on.at(foot + DVec3::new(x, y, z), turn);
    works.put(rod(1.1, 0.28), STEEL, at(4.4, 0.78, 0.85, DQuat::IDENTITY));
    works.put(rod(3.9, 0.05), STEEL, at(2.9, 0.62, 0.0, DQuat::from_rotation_z(0.03)));
    works.put(rod(0.5, 0.2), IRON, at(5.0, 0.7, 0.0, DQuat::IDENTITY));
    works.put(rod(1.9, 0.04), IRON, at(0.02, 1.15, 0.0, across()));
    ram(works, &on, &seen.ram);
    let wheels: Vec<Wheel> = t.wheels();
    for pair in wheels.chunks(2) {
        axle(works, world, pair, RIM)?;
    }
    let paint = if t.parked().runs { SAND } else { CLAY };
    let bed = held(world, seen.bed)?;
    let heap = |up: f64, share: DVec3| {
        seen.load.map_or_else(
            || Placed::at(bed.pose.position).scaled(Vec3::splat(1e-3)),
            |(middle, turn, size)| {
                // A little into its floor and clear of its sides.
                let size = DVec3::new(size.x - 0.03, size.y + 0.02, size.z - 0.04) * share;
                bed.at(middle + turn * (DVec3::Y * (up * size.y)), turn).scaled(size.as_vec3())
            },
        )
    };
    let one = Shape::cuboid(DVec3::ONE);
    works.put(one, paint, heap(0.0, DVec3::ONE));
    works.put(one, paint, heap(0.9, DVec3::new(0.72, 0.5, 0.66)));
    Some(())
}

/// The ram: its barrel, and its plungers one in the other, the widest out first.
fn ram(works: &mut Works, on: &Held, r: &Ram) {
    let [foot, eye] = r.ends;
    let way = (eye - foot).normalize_or(DVec3::Y);
    let turn = DQuat::from_rotation_arc(DVec3::X, way);
    let mut out = (eye - foot).length() - r.shut;
    let barrel = 0.94 * r.shut;
    let widest = r.plungers.iter().copied().fold(0.0, f64::max);
    works.put(rod(barrel, 0.5 * widest + 0.012), VEIL, on.at(foot + way * (0.5 * barrel), turn));
    let mut end = barrel;
    for (k, wide) in (1_u32..).zip(r.plungers) {
        let more = out.clamp(0.0, r.each);
        out -= more;
        // Shut, each still stands a finger out of the one round it.
        end += more + 0.012;
        let long = barrel - 0.02 * f64::from(k);
        works.put(rod(long, 0.5 * wide), STEEL, on.at(foot + way * (end - 0.5 * long), turn));
    }
    for p in [foot, eye] {
        works.put(rod(0.3, 0.05), IRON, on.at(p, across()));
    }
}
