//! What a crew's craft move that is no body of the world's: the blades of rotors, propellers and screws, the rudders, and the wheels
//! that are springs and tyres alone ([`super::wheel`]). Read for a drawing, from the angles the physics itself keeps, so that nothing a
//! player sees at work stands still (`PLAN.md` §14.2).

use kn_couple_air_water::RotorMount;
use kn_hydro::Screw;
use kn_math::{DQuat, DVec3, det};
use kn_physics::{JointMotion, Pose, World};

use core::f64::consts::{PI, TAU};

use crate::seen::Roll;

/// A blade's thickness as drawn, over its chord.
const THICK: f64 = 0.06;
/// Where a blade's chord and pitch are read, of the radius: the usual station.
const STATION: f64 = 0.7;

/// A rotor's blades and the disc they sweep, for a drawing that shows one or the other by how fast they turn.
#[derive(Clone, Debug, PartialEq)]
pub struct Sweep {
    /// The blades, as boxes (size, m, and place), at their flap and as long as they are left.
    pub blades: Vec<(DVec3, Pose)>,
    /// How fast they turn about the disc's normal, rad/s.
    pub rate: f64,
    /// The disc's middle and radius, m; its normal is its own `x`.
    pub disc: Pose,
    /// The disc's radius, m.
    pub radius: f64,
    /// The share of the disc the blades cover at 0.7 of its radius.
    pub covers: f64,
}

/// What a crew's craft move beside their bodies.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Seen {
    /// Their rotors, propellers and screws.
    pub sweeps: Vec<Sweep>,
    /// Their rudders and other plates, as boxes: size, m, and place.
    pub plates: Vec<(DVec3, Pose)>,
    /// Their wheels.
    pub wheels: Vec<Roll>,
}

/// The rotor on `mount`: its blades at their flap, turning as fast as its shaft does; none where it is off its shaft.
#[must_use]
pub fn rotor(world: &World, mount: &RotorMount) -> Option<Sweep> {
    if world.is_broken(mount.shaft) {
        return None;
    }
    let blade = &mount.rotor.blade;
    let (radius, chord) = (blade.radius.value(), blade.chord.value());
    let (middle, out) = tips(world, mount)?;
    let hub = world.pose(mount.carrier)?.compose(&mount.hub).rotation * DVec3::Z;
    // The plane its tips go round in: of three or more, through them; of two, square to the line between them.
    let across = match (tip(world, mount, 1), blade.count > 2) {
        (Some(second), true) => out.cross(second - middle),
        _ => out.cross(hub.cross(out)),
    };
    let normal = across.try_normalize().map_or(hub, |n| n * n.dot(hub).signum());
    let rate = match world.joint_motion(mount.shaft) {
        Some(JointMotion::Turning { rate, .. }) => rate.value(),
        _ => 0.0,
    };
    Some(Sweep {
        blades: (0..blade.count).filter_map(|b| whole(world, mount, b)).collect(),
        rate,
        disc: Pose::new(middle, DQuat::from_rotation_arc(DVec3::X, normal)),
        radius: out.length(),
        covers: f64::from(blade.count) * chord / (TAU * STATION * radius),
    })
}

/// Blade `b` of `mount` as a box, as long as it is left.
pub(super) fn whole(world: &World, mount: &RotorMount, b: u32) -> Option<(DVec3, Pose)> {
    let blade = &mount.rotor.blade;
    let radius = blade.radius.value() * mount.state.left(b);
    Some((DVec3::new(radius, blade.chord.value(), 0.02), along(world, mount, b, DVec3::X * (radius / 2.0))?))
}

/// The middle of a rotor's blade tips, and the way from it to the first blade's: in the plane the tips go round in, however
/// the blades cone and tilt.
pub(super) fn tips(world: &World, mount: &RotorMount) -> Option<(DVec3, DVec3)> {
    let count = mount.rotor.blade.count;
    let tips: Vec<DVec3> = (0..count).filter_map(|b| tip(world, mount, b)).collect();
    let middle = tips.iter().sum::<DVec3>() / f64::from(count.max(1));
    Some((middle, *tips.first()? - middle))
}

/// Where blade `b` of `mount` ends.
fn tip(world: &World, mount: &RotorMount, b: u32) -> Option<DVec3> {
    let reach = mount.rotor.blade.radius.value() * mount.state.left(b);
    Some(along(world, mount, b, DVec3::X * reach)?.position)
}

/// The place `at` on blade `b` of `mount`, in the blade's own axes: `x` out along it, `y` toward its leading edge and `z`
/// up its normal, at its azimuth and flap now.
pub(super) fn along(world: &World, mount: &RotorMount, b: u32, at: DVec3) -> Option<Pose> {
    let hub = world.pose(mount.carrier)?.compose(&mount.hub);
    let share = f64::from(b) / f64::from(mount.rotor.blade.count.max(1));
    let psi = mount.state.azimuth.value() + TAU * share + mount.ahead(b);
    // Out along the blade, up by its flap about the axis −e_T.
    let turn = DQuat::from_rotation_z(psi) * DQuat::from_rotation_y(-mount.state.flap(&mount.rotor, b));
    Some(hub.compose(&Pose::new(turn * at, turn)))
}

/// `screw` at `shaft`, whose own `x` is ahead, turned `angle` rad and turning at `rate` rad/s: right-handed, its blades pitched as they are
/// at 0.7 of the radius.
#[must_use]
pub fn screw(screw: Screw, shaft: Pose, angle: f64, rate: f64) -> Sweep {
    let (pitch, area, count) = match screw {
        Screw::Open(s) => (s.pitch_ratio, s.area_ratio, s.blades),
        // A Ka 4-70.
        Screw::Ducted(s) => (s.pitch_ratio, 0.7, 4),
    };
    let radius = 0.5 * screw.diameter().value();
    let count = f64::from(count);
    // The blades' area shared among them, each as long as the radius less the hub's fifth.
    let chord = area * PI * radius / (0.8 * count);
    let twist = DQuat::from_rotation_x(det::atan(pitch / (STATION * PI)));
    // Out of the shaft along `y`, the way it turns `z`, ahead `x`: a blade's own `x`, `y` and `z`.
    let first = DQuat::from_xyzw(0.5, 0.5, 0.5, 0.5);
    let blades = core::iter::successors(Some(0.0), |b| Some(b + 1.0)).take_while(|b| *b < count).map(|b| {
        let turn = DQuat::from_rotation_x(angle + TAU * b / count);
        let place = Pose::new(turn * (DVec3::Y * (0.6 * radius)), turn * first * twist);
        (DVec3::new(0.8 * radius, chord, THICK * chord), shaft.compose(&place))
    });
    Sweep {
        blades: blades.collect(),
        rate,
        disc: shaft,
        radius,
        covers: det::min(count * chord / (TAU * STATION * radius), 1.0),
    }
}

#[cfg(test)]
mod tests;
