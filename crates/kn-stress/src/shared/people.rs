//! The site's people: the player and six workers in full bodies, each walking a lane of its own over concrete, mud, a
//! ramp and stairs, one with a crate; twelve more about the walkways beside them in reduced bodies; and the town's
//! crowd beyond, kinematic and statistical (`person.md` §5.2).

use kn_math::DVec3;
use kn_person::crowd::LodPolicy;
use kn_physics::{BodyDesc, Material, Pose, Shape, World};

use crate::person::town::crowd;
use crate::person::{Lane, LaneKind, Observer, Party, Walker};

/// The player's lane, then the workers'.
const LANES: [LaneKind; 7] = [
    LaneKind::Level,
    LaneKind::Carrying,
    LaneKind::Mud,
    LaneKind::Level,
    LaneKind::Ramp(5.0),
    LaneKind::Stairs,
    LaneKind::Level,
];
/// Where the lanes start, m along x and z, and their pitch along z.
const START: [f64; 2] = [60.0, 100.0];
const PITCH: f64 = 2.0;
/// Where the lanes' people's collision groups start: past the vehicles' and their tools'.
const GROUP: u32 = 5_000;
/// The walkways' centre and their floor's half width, m: beside the vehicles' lines, clear of all of them.
const WALKWAYS: DVec3 = DVec3::new(-60.0, 0.0, 100.0);
const FLOOR: f64 = 45.0;
/// People on the walkways.
const NEAR: u32 = 12;
/// The crowd's levels: the design's bands with no full bodies, since the player and the six workers are §3.1's seven.
const LEVELS: LodPolicy = LodPolicy { full_count: 0, ..LodPolicy::DESIGN };

/// Where the player stands at the start.
pub(super) const PLAYER: DVec3 = DVec3::new(START[0], 0.0, START[1]);

/// The people in `world`. `None` where a body cannot be built.
pub(super) fn party(world: &mut World) -> Option<Party> {
    let floor = BodyDesc::fixed(
        Shape::cuboid(DVec3::new(2.0 * FLOOR, 1.0, 2.0 * FLOOR)),
        Material { friction: 0.7, ..Material::CONCRETE },
        Pose::at(WALKWAYS - DVec3::Y * 0.5),
    );
    world.add_body(&floor).ok()?;
    let mut party = Party::new();
    party.set_crowd(crowd(WALKWAYS, 1, NEAR, LEVELS), Observer::At(WALKWAYS));
    for (k, kind) in (0u32..).zip(LANES) {
        let lane = Lane { kind, start: START[0], z: START[1] + PITCH * f64::from(k), floor: 0.0 };
        lane.build(world).ok()?;
        party.add_walker(Walker::new(world, lane, GROUP + k, 24 * k).ok()?);
    }
    Some(party)
}
