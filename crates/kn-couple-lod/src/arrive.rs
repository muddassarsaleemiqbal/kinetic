//! A far vehicle come near (`docs/design/lod-systems.md` §3.2): a whole vehicle, built and settled on a level road
//! beforehand, set down where its statistical twin is ([`kn_lod_systems::StatWorld::bring_near`]), already rolling.
//!
//! Set down as it stands on its own springs and tyres, it neither drops nor bounces, and its wheels turn as they roll,
//! so its tyres have nothing to spin up.

use kn_lod_mech::Vehicle;
use kn_math::{DQuat, DVec3};
use kn_physics::{Pose, TeleportError, World};
use kn_units::{Meters, MetersPerSecond};

/// The road under a vehicle at arc length `along` of a straight road heading along `+x` from the origin, `height`
/// giving its height: the point on it, its `x` axis up the grade over `base` metres of road, `base` centred there.
#[must_use]
pub fn on_straight(height: impl Fn(Meters) -> Meters, along: Meters, base: Meters) -> Pose {
    let half = 0.5 * base.value();
    let [behind, ahead] = [-half, half].map(|d| height(Meters::new(along.value() + d)).value());
    let way = DVec3::new(2.0 * half, ahead - behind, 0.0).normalize_or(DVec3::X);
    Pose::new(DVec3::new(along.value(), 0.5 * (behind + ahead), 0.0), DQuat::from_rotation_arc(DVec3::X, way))
}

/// Sets `vehicle` down in `world` on `road` (a point of the road, `x` its way and `y` its normal), rolling at `speed`
/// on wheels of rolling radius `radius`. `standing` is its frame's pose in `road`'s frame where it stood settled on a
/// level one, its joints as they are now.
///
/// # Errors
///
/// [`World::launch`]'s: no such frame, or one that hangs from the ground.
pub fn arrive(
    world: &mut World,
    vehicle: &Vehicle,
    (road, standing): (Pose, Pose),
    (speed, radius): (MetersPerSecond, Meters),
) -> Result<(), TeleportError> {
    let (way, up) = (road.rotation * DVec3::X, road.rotation * DVec3::Y);
    let turn = up.cross(way) * (speed.value() / radius.value());
    let turning: Vec<_> = vehicle.wheels.iter().map(|w| (w.hub, turn)).collect();
    world.launch(vehicle.frame, road.compose(&standing), (way * speed.value(), DVec3::ZERO), &turning)
}
