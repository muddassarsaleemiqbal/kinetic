//! The hauler's body (`docs/catalogue/coverage-machines.md`, ADT: "body and tipping"; decision §1124): a plate shell on a hinge behind the bogie,
//! raised by two rams, one either side, from the rear frame's front end to its flanks.
//!
//! Its load lies on its floor by its own weight and friction, for its tail is open: it slides out once the floor is steep enough, or hangs on
//! where it sticks ([`BedLoad`]). It is what the rear axles and the rear frame feel, high up over them while it hangs on.

use kn_couple_terrain::{BedLoad, Floor};
use kn_math::{DQuat, DVec3};
use kn_physics::{Assembly, BodyDesc, BodyId, JointId, JointKind, JointMotion, Material, Part, Pose, Shape, World};
use kn_terrain_soil::Ledger;
use kn_units::{Meters, Radians};

use crate::rig::Rig;
use crate::scenes::machine::{Act, pinned};
use crate::traction::bench::haul::Tray;

/// Its length, its sides' height, its width, and its plate with its ribs: the floor's and the walls', m.
const SHELL: [f64; 5] = [5.0, 1.15, 2.5, 0.020, 0.012];
/// The floor's front edge from the steering joint, along and over the wheels' centres, m; and the hinge, under the floor and ahead of its tail.
const FRONT: [f64; 2] = [-1.1, 0.95];
const HINGE: [f64; 2] = [-5.0, 0.80];
/// How far it goes up, degrees.
pub(super) const TIPPED: f64 = 70.0;
/// Its rams: bore, rod, stroke and hose, m, and their length shut; pinned from the hinge so far ahead and up, on the frame and on the body, and
/// so far out from the middle.
const RAMS: (f64, f64, f64, f64) = (0.140, 0.090, 1.75, 4.0);
const SHUT: f64 = 2.60;
const FOOT: [f64; 2] = [4.2, -0.4];
const EYE: [f64; 2] = [1.6, 0.2];
const OUT: f64 = 0.62;
/// Steel's density, kg/m³.
const STEEL: f64 = 7_850.0;

/// Its mass empty, kg, and its rams' both, each a barrel and a rod over 0.55 of its length ([`pinned`]).
pub(super) const EMPTY: f64 = {
    let [long, deep, wide, floor, wall] = SHELL;
    STEEL * (long * wide * floor + (2.0 * long + wide) * deep * wall)
};
pub(super) const HOISTS: f64 = 2.0 * STEEL * core::f64::consts::PI * 0.55 * 2.67 * (0.080 * 0.080 + 0.045 * 0.045);

/// The body.
#[derive(serde::Serialize, serde::Deserialize)]
pub(crate) struct Bed {
    pub(super) body: BodyId,
    hinge: JointId,
    pub(super) load: BedLoad,
    /// Its floor's front edge in the body's own frame, m.
    edge: DVec3,
}

impl Bed {
    /// Down on `frame` of the machine numbered `id` at `pose`, going at `speed`, with `soil` in it; and its rams, for their oil. `None` for a part
    /// refused.
    pub(super) fn new(
        world: &mut World,
        id: u32,
        (frame, pose, speed): (BodyId, Pose, f64),
        mut soil: Ledger,
    ) -> Option<(Self, Vec<Act>)> {
        let [long, deep, wide, floor, wall] = SHELL;
        let plate = |size: DVec3, at: DVec3| (Part::new(Shape::cuboid(size), at), Material::STEEL);
        let made = Assembly::of(&[
            plate(DVec3::new(long, floor, wide), DVec3::Y * (-0.5 * deep)),
            plate(DVec3::new(wall, deep, wide), DVec3::X * (0.5 * long)),
            plate(DVec3::new(long, deep, wall), DVec3::Z * (-0.5 * wide)),
            plate(DVec3::new(long, deep, wall), DVec3::Z * (0.5 * wide)),
        ])?;
        let middle = DVec3::new(FRONT[0] - 0.5 * long, FRONT[1] + 0.5 * deep, 0.0);
        let at = pose.compose(&Pose::new(middle, DQuat::IDENTITY));
        let ahead = pose.rotation * DVec3::X * speed;
        let mut desc = BodyDesc::dynamic(Shape::cuboid(DVec3::new(long, deep, wide)), Material::STEEL, at);
        desc.velocity = ahead;
        let body = world.add_body(&desc).ok()?;
        if !world.reshape(body, &made) {
            return None;
        }
        world.set_group(body, id);
        let point = |[x, y]: [f64; 2], z: f64| pose.transform_point(DVec3::new(HINGE[0] + x, HINGE[1] + y, z));
        let across = pose.rotation * DVec3::Z;
        let limits = Some([0.0, TIPPED.to_radians()].map(Radians::new));
        let mut rig = Rig::new(world, id);
        rig.going = ahead;
        let hinge = rig.joint(JointKind::Hinge { limits }, frame, body, point([0.0; 2], 0.0), across)?;
        let mut rams = Vec::new();
        for side in [-OUT, OUT] {
            let (p, q) = (point(FOOT, side), point(EYE, side));
            pinned(&mut rig, &mut rams, (frame, body), (p, q, across), RAMS, (q - p).length() - SHUT)?;
        }
        // Its own centre lies low, so its floor is reckoned from where that is now.
        let on = world.pose(body)?.inverse();
        let edge = |x: f64| on.transform_point(pose.transform_point(DVec3::new(x, FRONT[1] + 0.5 * floor, 0.0)));
        let ends = [edge(FRONT[0]), edge(FRONT[0] - long)];
        let mut load = BedLoad::new(id * 100 + 50, body, id, Floor { ends, up: DVec3::Y, width: Meters::new(wide) })?;
        // Its tail has no gate.
        load.open(true);
        if soil.total() > 0 && !load.fill(world, &mut soil) {
            return None;
        }
        Some((Self { body, hinge, load, edge: ends[0] }, rams))
    }

    /// Its mass with its load, kg, and where its middle is along the machine from the steering joint, down, m.
    pub(super) fn mass(&self) -> f64 {
        EMPTY + self.load.soil().mass().value()
    }

    /// See [`Self::mass`].
    pub(super) const fn along() -> f64 {
        FRONT[0] - 0.5 * SHELL[0]
    }

    /// How far it is up, rad, and how fast it goes.
    pub(super) fn up(&self, world: &World) -> (f64, f64) {
        match world.joint_motion(self.hinge) {
            Some(JointMotion::Turning { angle, rate }) => (angle.value(), rate.value()),
            _ => (0.0, 0.0),
        }
    }

    /// Itself, for a drawing.
    pub(super) fn tray(&self) -> Tray {
        let [long, deep, wide, ..] = SHELL;
        Tray { body: self.body, edge: self.edge, size: [long, deep, wide], load: self.lies() }
    }

    /// Its load as a block in the body's own frame: its middle and its size, m; none where it is empty.
    fn lies(&self) -> Option<[DVec3; 2]> {
        let [front, long] = self.load.stands().map(Meters::value);
        let high = self.load.height();
        let size = DVec3::new(long, high, SHELL[2] - 0.04);
        let at = self.edge + DVec3::new(-front - 0.5 * long, 0.5 * high, 0.0);
        (high > 1e-3).then_some([at, size])
    }
}
