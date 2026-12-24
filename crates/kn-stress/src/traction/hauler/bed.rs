//! The hauler's body (`docs/catalogue/coverage-machines.md`, ADT: "body and tipping"; decision §1124): a plate shell on a hinge behind the bogie,
//! raised by two rams, one either side, from the rear frame's front end to its flanks.
//!
//! Its load lies on its floor by its own weight and friction, for its tail is open: it slides out once the floor is steep enough, or hangs on
//! where it sticks ([`BedLoad`]). It is what the rear axles and the rear frame feel, high up over them while it hangs on.

use kn_couple_machines::{Weigher, WeigherSpec};
use kn_couple_terrain::{BedLoad, Floor};
use kn_math::{DQuat, DVec3};
use kn_physics::{Assembly, BodyDesc, BodyId, JointId, JointKind, JointMotion, Material, Part, Pose, Shape, World};
use kn_terrain_soil::Ledger;
use kn_terrain_world::GRAVITY;
use kn_units::{Kilograms, Meters, MetersPerSecond, Newtons, Pascals, Radians, Seconds};

use crate::rig::Rig;
use crate::scenes::machine::{Act, pinned, seal_friction};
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
/// How far up it is while it is weighed, rad: from where the frame has stopped nodding at the start to where gravel begins to slide.
const BAND: [f64; 2] = [0.10, 0.32];
/// Where a load that lies level in it has its middle from the hinge, ahead and up, down, m: as far ahead as its floor's, and as high as a full
/// load's.
const LOAD: [f64; 2] = [FRONT[0] - 0.5 * SHELL[0] - HINGE[0], 0.62];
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
    /// What weighs its load by its rams' oil as it goes up.
    weigher: Weigher,
}

/// How far out its rams are at `up`, rad, from pin to pin, m.
pub(super) fn ram(up: f64) -> f64 {
    let (s, c) = (libm::sin(up), libm::cos(up));
    // It goes up as its front does, about a hinge at its tail.
    let [x, y] = [EYE[0] * c - EYE[1] * s, EYE[0] * s + EYE[1] * c];
    libm::hypot(x - FOOT[0], y - FOOT[1])
}

/// Its weigher, set up by work alone: what the rams' force puts in along their rods over the band is what the body and its load gain in height
/// (decision §1128).
fn weigher() -> Weigher {
    let [low, high] = BAND;
    let gain = |[x, y]: [f64; 2]| x * (libm::sin(high) - libm::sin(low)) + y * (libm::cos(high) - libm::cos(low));
    let (from, to) = (ram(low), ram(high));
    let per = GRAVITY / (to - from);
    // Its own middle by its plates', the walls' halfway up it and the front wall's at its front; and half of its rams rides on its eyes.
    let [long, deep, wide, floor, wall] = SHELL;
    let (front, whole) = (deep * wide * wall, EMPTY / STEEL);
    let own =
        [LOAD[0] + 0.5 * long * front / whole, FRONT[1] - HINGE[1] + 0.5 * deep * (1.0 - long * wide * floor / whole)];
    Weigher::new(WeigherSpec {
        bore: Meters::new(RAMS.0),
        rod: Meters::new(RAMS.1),
        rams: 2.0,
        empty: Newtons::new(per * (EMPTY * gain(own) + 0.5 * HOISTS * gain(EYE))),
        friction: Newtons::new(2.0 * seal_friction(RAMS.0).force.value()),
        rub: 0.0,
        band: (MetersPerSecond::new(0.03), MetersPerSecond::new(0.4)),
        over: (Meters::new(from), Meters::new(to)),
        lever: per * gain(LOAD),
    })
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
        Some((Self { body, hinge, load, edge: ends[0], weigher: weigher() }, rams))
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

    /// Shows its weigher the rams' `pressures`, their caps' and their rod ends', `h` seconds on.
    pub(super) fn weigh(&mut self, world: &World, pressures: [Pascals; 2], h: f64) {
        let (up, rate) = self.up(world);
        let speed = (ram(up + 1e-4) - ram(up - 1e-4)) / 2e-4 * rate;
        self.weigher.watch(pressures, Meters::new(ram(up)), MetersPerSecond::new(speed), Seconds::new(h));
    }

    /// What the weigher made of its load when it last went up, kg.
    pub(super) fn weighed(&self) -> Option<f64> {
        self.weigher.raised().map(Kilograms::value)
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
