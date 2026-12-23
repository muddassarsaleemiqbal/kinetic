//! A slipway (`career-workshop.md`, "dock and slipway"; `air-water-hydro.md` §9, launching): an 8 t workboat in a steel cradle on wheels, let down a
//! concrete ramp into the water by an electric winch at its head, and hauled out again.
//!
//! Nothing says that the boat is launched. She sits in the cradle by contact alone, her keel on its blocks and her bottom between its
//! side pads; the water takes her weight off it as it deepens round her, stern first, till she lifts clear and lies to a painter from the
//! cradle's head. Hauled back, the cradle comes up under her between its guide posts and she settles on it. The winch's pull is the
//! part of what stands on the ramp that leans down it.
//!
//! `act` pays the winch out, or hauls it in.

use kn_couple_air_water::Swell;
use kn_geom::{Part, Parts};
use kn_math::{DMat3, DQuat, DVec3, det};
use kn_physics::{
    Anchor, Assembly, BodyDesc, BodyId, Drum, ExternalKind, ExternalRowId, JointDesc, JointKind, Material, Pose,
    RopeDesc, RopeId, RowSide, Sense, Shape, World,
};
use kn_units::{Kilograms, KilogramsPerCubicMeter, KilogramsPerMeter, Meters, Newtons, Seconds};

use super::boat::{Boat, Class, GRAVITY, SEA};
use super::crew::Scene;
use super::fleet::{PER_FRAME, STEPS};

/// The ramp falls a metre in eight, usual for boats on wheels; how far it reaches down and up from the waterline, m, and its breadth.
const FALL: f64 = 0.125;
const REACH: [f64; 2] = [-34.0, 20.0];
const BREADTH: f64 = 6.0;
/// Steel's density, kg/m³.
const STEEL: f64 = 7_850.0;
/// The cradle's mass, kg, and its wheels': radius, breadth and mass, how many a side and how far apart, and how far out, m.
const CRADLE: f64 = 1_400.0;
const WHEEL: [f64; 3] = [0.15, 0.1, 40.0];
const AXLES: [f64; 3] = [-2.8, 0.0, 2.8];
const TRACK: f64 = 1.05;
/// The cradle's frame, m, over its wheels' axles by [`RAISE`].
const FRAME: DVec3 = DVec3::new(7.0, 0.16, 1.8);
const RAISE: f64 = 0.15;
/// How high her keel lies over the frame's middle, m: on blocks as broad as they are high.
const BLOCKS: f64 = 0.38;
/// Her bottom's deadrise, rad, her side pads' place off her keel, m, and how far they stand clear of her sitting upright, m.
const DEADRISE: f64 = 0.261_799_39;
const PADS: f64 = 1.1;
const CLEAR: f64 = 0.01;
/// The guide posts: how far off her keel and how high, m.
const POSTS: [f64; 2] = [1.78, 2.2];
/// Her keel under her middle, m, and where its flat stretch's middle is from her own, m.
const KEEL: f64 = -0.9;
const SEAT: f64 = -0.95;
/// Where the cradle starts up the ramp, m, and how far the winch lets it down, m.
const START: f64 = 9.0;
const PAYS: f64 = 24.0;
/// The winch: its drum's radius and breadth, m, its speed at the rope, m/s, its greatest pull, N, and how high its rope leads off the ramp, m.
const WINCH: [f64; 5] = [0.2, 0.5, 0.25, 40_000.0, 0.45];
/// How fast its motor gathers way and loses it, m/s² at the rope.
const EASES: f64 = 0.2;
/// The rope's diameter, m: 16 mm of wire, 58 % of its circle steel at 100 GPa (Feyrer, *Wire Ropes*, 2nd ed., 2015).
const ROPE: f64 = 0.016;
/// The painter from the cradle's head to her bow: its length, m, stiffness, N/m, and damping, N s/m: a nylon line.
const PAINTER: [f64; 3] = [2.7, 2.0e4, 6.0e3];

/// The slipway, its cradle and its boat.
pub struct Slipway {
    scene: Scene,
    boat: Option<Boat>,
    cradle: Option<Cradle>,
    /// Which way the winch runs: out, in, or held.
    way: f64,
    /// The rope let out, m, and how fast it is being hauled in, m/s.
    out: f64,
    hauls: f64,
}

/// The cradle and its winch.
struct Cradle {
    frame: BodyId,
    wheels: Vec<BodyId>,
    rope: RopeId,
    motor: ExternalRowId,
}

/// What the slip shows.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Slipping {
    /// How far the cradle is up the ramp from the waterline, m.
    pub up: f64,
    /// The winch's pull, N.
    pub pull: f64,
    /// The share of the boat's weight the water carries.
    pub floats: f64,
    /// How far her keel lies off the cradle's blocks, at its middle, m.
    pub clear: f64,
    /// How far she heels, rad.
    pub heel: f64,
}

impl Default for Slipway {
    fn default() -> Self {
        Self::new()
    }
}

impl Slipway {
    /// The boat in her cradle at the head of the ramp, high and dry.
    #[must_use]
    pub fn new() -> Self {
        let mut scene = Scene::new(None);
        let world = scene.world_mut();
        let turn = lean();
        let long = REACH[1] - REACH[0];
        let slab = Shape::cuboid(DVec3::new(long, 1.0, BREADTH));
        let at = turn * DVec3::new(0.5 * (REACH[0] + REACH[1]), -0.5, 0.0);
        let _ = world.add_body(&BodyDesc::fixed(slab, Material::CONCRETE, Pose::new(at, turn)));
        let cradle = Cradle::stand(world);
        let boat = Boat::launch(world, Class::Workboat, DVec3::ZERO, 0.0, false).ok().map(|mut boat| {
            boat.drives.clear();
            let seat = DVec3::new(START - SEAT, WHEEL[0] + RAISE + BLOCKS - KEEL, 0.0);
            let _ = world.teleport(boat.body(), Pose::new(turn * seat, turn), DVec3::ZERO, DVec3::ZERO);
            if let Some(made) = hull(world, boat.body()) {
                let _ = world.reshape(boat.body(), &made);
            }
            boat
        });
        Self { scene, boat, cradle, way: 0.0, out: 0.0, hauls: 0.0 }
    }

    /// Lets the winch out if it is hauled in or hauling, and hauls it in else.
    pub fn act(&mut self) {
        self.way = if self.way > 0.0 || self.out <= 0.0 { -1.0 } else { 1.0 };
    }

    /// One 60 fps frame.
    pub fn frame(&mut self) {
        let dt = Seconds::new(1.0 / f64::from(STEPS));
        for _ in 0..PER_FRAME {
            self.wind(dt.value());
            let world = &mut self.scene.world;
            if let Some(boat) = &mut self.boat {
                let _ = boat.load(world, &|_| Meters::new(0.0), Swell::CALM, dt);
                if let Some(cradle) = &self.cradle {
                    cradle.sink(world);
                    cradle.hold(world, boat.body());
                }
            }
            let _ = self.scene.step();
        }
    }

    /// The winch for the coming step of `dt` seconds.
    fn wind(&mut self, dt: f64) {
        let Some(cradle) = &self.cradle else { return };
        let [radius, _, speed, most, _] = WINCH;
        // Slowing as it nears either end, so that it stops there.
        let left = det::max(if self.way > 0.0 { self.out } else { PAYS - self.out }, 0.0);
        let runs = self.way * det::min(speed, det::sqrt(2.0 * EASES * left));
        self.hauls += det::clamp(runs - self.hauls, -EASES * dt, EASES * dt);
        self.out = det::clamp(self.out - self.hauls * dt, 0.0, PAYS);
        // Its brake holds it where it does not run. The rope runs at its own middle's radius.
        let radius = radius + 0.5 * ROPE;
        let kind = ExternalKind::Bounded { cap: most * radius, slope: 0.0, rate: -self.hauls / radius };
        self.scene.world.set_external_row(cradle.motor, kind);
    }

    /// The world.
    #[must_use]
    pub const fn world(&self) -> &World {
        self.scene.world()
    }

    /// Where the boat is, for the camera to follow.
    #[must_use]
    pub fn place(&self) -> Option<DVec3> {
        Some(self.world().pose(self.boat.as_ref()?.body())?.position)
    }

    /// The boat's body, whose collider is not all of her.
    #[must_use]
    pub fn boat(&self) -> Option<BodyId> {
        self.boat.as_ref().map(Boat::body)
    }

    /// Her hull's shell where she is, as triangles, to draw.
    #[must_use]
    pub fn hull(&self) -> Vec<[DVec3; 3]> {
        self.boat.as_ref().map(|b| b.faces(self.world())).unwrap_or_default()
    }

    /// The painter as a box: size, m, and place.
    #[must_use]
    pub fn painter(&self) -> Option<(DVec3, Pose)> {
        let [from, to, along, _] = self.cradle.as_ref()?.painter(self.world(), self.boat()?)?;
        let turn = DQuat::from_rotation_arc(DVec3::X, along.try_normalize()?);
        Some((DVec3::new(along.length(), 0.03, 0.03), Pose::new(0.5 * (from + to), turn)))
    }

    /// What the slip shows.
    #[must_use]
    pub fn slipping(&self) -> Option<Slipping> {
        let (boat, cradle) = (self.boat.as_ref()?, self.cradle.as_ref()?);
        let (hull, frame) = (self.world().pose(boat.body())?, self.world().pose(cradle.frame)?);
        let keel = frame.inverse().transform_point(hull.transform_point(DVec3::new(SEAT, KEEL, 0.0)));
        let abeam = hull.rotation * DVec3::Z;
        Some(Slipping {
            up: (lean().inverse() * frame.position).x,
            pull: self.world().rope_tension(cradle.rope, 0)?.value(),
            floats: boat.hull.last().force.y / (Class::Workboat.mass() * GRAVITY),
            clear: keel.y - BLOCKS,
            heel: det::atan2(-abeam.y, det::hypot(abeam.x, abeam.z)),
        })
    }
}

/// The ramp's lean: +x up it.
fn lean() -> DQuat {
    DQuat::from_rotation_z(det::atan(FALL))
}

impl Cradle {
    /// The cradle standing on the ramp at [`START`], made fast to the winch at its head. `None` if the world refuses a part.
    fn stand(world: &mut World) -> Option<Self> {
        let turn = lean();
        let axle = WHEEL[0];
        let middle = Pose::new(turn * DVec3::new(START, axle + RAISE, 0.0), turn);
        let desc = BodyDesc::dynamic(Shape::cuboid(FRAME), Material::STEEL, middle);
        let frame = world.add_body(&desc).ok()?;
        if !world.reshape(frame, &made()?) {
            return None;
        }
        let across = turn * DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
        let [radius, broad, mass] = WHEEL;
        let mut wheels = Vec::new();
        for (x, z) in AXLES.into_iter().flat_map(|x| [(x, -TRACK), (x, TRACK)]) {
            let shape = Shape::Cylinder { half_length: Meters::new(0.5 * broad), radius: Meters::new(radius) };
            let at = middle.transform_point(DVec3::new(x, -RAISE, z));
            let wheel = solid(world, (shape, mass), Pose::new(at, across))?;
            hinge(world, (frame, wheel), at)?;
            wheels.push(wheel);
        }
        let (post, drum) = winch(world, across)?;
        let rope = reeve(world, drum, frame)?;
        let joint = hinge(world, (post, drum), world.pose(drum)?.position)?;
        let side = RowSide::Joint { joint, j: DVec3::X };
        let still = ExternalKind::Bounded { cap: WINCH[3] * WINCH[0], slope: 0.0, rate: 0.0 };
        let motor = world.add_external_row(&[side], still).ok()?;
        Some(Self { frame, wheels, rope, motor })
    }

    /// What the water takes off the weight of its steel, by how much of its height is under.
    fn sink(&self, world: &mut World) {
        let parts =
            core::iter::once((self.frame, CRADLE, 0.5)).chain(self.wheels.iter().map(|w| (*w, WHEEL[2], WHEEL[0])));
        for (body, mass, half) in parts {
            let Some(at) = world.pose(body).map(|p| p.position) else { continue };
            let under = det::clamp(0.5 - 0.5 * at.y / half, 0.0, 1.0);
            world.apply_force(body, DVec3::Y * (under * mass / STEEL * SEA * GRAVITY), at);
        }
    }

    /// The painter's ends on the cradle's head and her stem, how far past its length it is drawn, m, and how fast, m/s.
    fn painter(&self, world: &World, boat: BodyId) -> Option<[DVec3; 4]> {
        let ends = [(self.frame, DVec3::new(0.5 * FRAME.x + 0.6, 0.9, 0.0)), (boat, DVec3::new(5.4, 0.6, 0.0))];
        let [a, b] = ends.map(|(body, on)| {
            let (pose, (v, w)) = (world.pose(body)?, world.velocity(body)?);
            let at = pose.transform_point(on);
            Some((at, v + w.cross(at - pose.position)))
        });
        let ((from, u), (to, v)) = (a?, b?);
        Some([from, to, to - from, v - u])
    }

    /// The painter's pull on both.
    fn hold(&self, world: &mut World, boat: BodyId) {
        let Some([from, to, along, parting]) = self.painter(world, boat) else { return };
        let [length, stiff, damped] = PAINTER;
        let far = along.length();
        if far <= length {
            return;
        }
        let way = along / far;
        let pull = way * det::max(stiff * (far - length) + damped * parting.dot(way), 0.0);
        world.apply_force(self.frame, pull, from);
        world.apply_force(boat, -pull, to);
    }
}

/// The cradle's steel: its frame, the keel blocks along it, a pad leaning to her bottom on either side, and the guide posts.
fn made() -> Option<Assembly> {
    let block = Shape::cuboid(DVec3::new(6.0, BLOCKS - 0.5 * FRAME.y, 0.3));
    let mut parts = vec![
        Part::new(Shape::cuboid(FRAME), DVec3::ZERO),
        Part::new(block, DVec3::Y * (0.5 * (BLOCKS + 0.5 * FRAME.y))),
    ];
    for side in [-1.0, 1.0] {
        let leaning = DQuat::from_rotation_x(-side * DEADRISE);
        let face = DVec3::new(0.0, BLOCKS + PADS * det::tan(DEADRISE) - CLEAR, side * PADS);
        let pad = Shape::cuboid(DVec3::new(4.5, 0.1, 0.35));
        parts.push(Part::new(pad, face - leaning * DVec3::Y * 0.05).turned(leaning));
        for x in [-2.8, 2.4] {
            let [off, high] = POSTS;
            parts.push(Part::new(Shape::cuboid(DVec3::new(0.12, high, 0.12)), DVec3::new(x, 0.5 * high, side * off)));
            parts.push(Part::new(Shape::cuboid(DVec3::new(0.12, 0.12, 1.0)), DVec3::new(x, 0.0, side * (off - 0.5))));
        }
    }
    let size = DVec3::new(FRAME.x, 1.0, 2.0 * POSTS[0]);
    let square = size * size;
    let inertia = [square.y + square.z, square.x + square.z, square.x + square.y].map(|s| CRADLE * s / 12.0);
    let inertia = DMat3::from_diagonal(DVec3::from_array(inertia));
    Some(Assembly { parts: Parts::new(parts)?, mass: Kilograms::new(CRADLE), centre: DVec3::Y * 0.3, inertia })
}

/// Her hull as it touches the cradle, weighing what it did: her keel, both sides of her bottom, and her topsides.
pub(super) fn hull(world: &World, body: BodyId) -> Option<Assembly> {
    let (size, own) = (Class::Workboat.size(), world.mass(body)?);
    let long = 6.5;
    let half = 0.5 * size.z / det::cos(DEADRISE);
    let mut parts = vec![Part::new(Shape::cuboid(DVec3::new(long, 0.1, 0.12)), DVec3::new(SEAT, KEEL + 0.05, 0.0))];
    for side in [-1.0, 1.0] {
        let leaning = DQuat::from_rotation_x(-side * DEADRISE);
        let plate = Shape::cuboid(DVec3::new(long, 0.06, half));
        let at = DVec3::new(SEAT, KEEL, 0.0) + leaning * DVec3::new(0.0, 0.03, side * 0.5 * half);
        parts.push(Part::new(plate, at).turned(leaning));
    }
    let chine = KEEL + 0.5 * size.z * det::tan(DEADRISE);
    let high = 0.5 * size.y - chine;
    parts.push(Part::new(Shape::cuboid(DVec3::new(long, high, size.z)), DVec3::new(SEAT, chine + 0.5 * high, 0.0)));
    let inertia = DMat3::from_diagonal(DVec3::from_array(own.inertia.map(kn_units::KilogramMetersSquared::value)));
    Some(Assembly { parts: Parts::new(parts)?, mass: own.mass, centre: DVec3::ZERO, inertia })
}

/// The winch at the ramp's head: the post it stands on and its drum, its axis across the ramp.
fn winch(world: &mut World, across: DQuat) -> Option<(BodyId, BodyId)> {
    let [radius, broad, .., high] = WINCH;
    let at = lean() * DVec3::new(REACH[1] - 1.0, high - radius, 0.0);
    let stand = Shape::cuboid(DVec3::new(0.6, 0.5, 0.2));
    let beside = across * DVec3::X * (0.5 * broad + 0.12);
    let post = world.add_body(&BodyDesc::fixed(stand, Material::STEEL, Pose::new(at + beside, lean()))).ok()?;
    let barrel = Shape::Cylinder { half_length: Meters::new(0.5 * broad), radius: Meters::new(radius) };
    let drum = solid(world, (barrel, 150.0), Pose::new(at, across))?;
    Some((post, drum))
}

/// The winch's rope from the top of `drum` to the head of the cradle's `frame`.
fn reeve(world: &mut World, drum: BodyId, frame: BodyId) -> Option<RopeId> {
    let steel = 0.58 * core::f64::consts::FRAC_PI_4 * ROPE * ROPE;
    let wound = Drum {
        centre: DVec3::ZERO,
        axis: DVec3::X,
        radius: Meters::new(WINCH[0] + 0.5 * ROPE),
        width: Meters::new(WINCH[1]),
        spooled: Meters::new(PAYS + 5.0),
        sense: Sense::Positive,
    };
    let desc = RopeDesc {
        start: (drum, Anchor::Drum(wound)),
        sheaves: Vec::new(),
        end: (frame, DVec3::new(0.5 * FRAME.x, 0.0, 0.0)),
        diameter: Meters::new(ROPE),
        mass: KilogramsPerMeter::new(steel * STEEL),
        stiffness: Newtons::new(steel * 1.0e11),
        retardation: Seconds::new(0.01),
        tension: Newtons::new((Class::Workboat.mass() + CRADLE) * GRAVITY * FALL),
    };
    world.add_rope(&desc).ok()
}

/// A body of `shape` weighing `mass` at `pose`.
fn solid(world: &mut World, (shape, mass): (Shape, f64), pose: Pose) -> Option<BodyId> {
    let density = KilogramsPerCubicMeter::new(mass / shape.volume().value());
    world.add_body(&BodyDesc::dynamic(shape, Material { density, ..Material::STEEL }, pose)).ok()
}

/// A hinge across the ramp between two bodies at `at`.
fn hinge(world: &mut World, (parent, child): (BodyId, BodyId), at: DVec3) -> Option<kn_physics::JointId> {
    let (p, c) = (world.pose(parent)?, world.pose(child)?);
    let frame = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
    let mut desc = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::ZERO, DVec3::X);
    desc.anchor_parent = p.inverse().transform_point(at);
    desc.frame_parent = p.rotation.inverse() * frame;
    desc.anchor_child = c.inverse().transform_point(at);
    desc.frame_child = c.rotation.inverse() * frame;
    world.ignore_contacts(parent, child);
    world.add_joint(parent, child, &desc).ok()
}

#[cfg(test)]
mod tests {
    use super::{CRADLE, GRAVITY, PAYS, SEA, START, STEEL, Slipping, Slipway, WHEEL, WINCH};

    fn run(slip: &mut Slipway, seconds: f64) -> Vec<Slipping> {
        let frames = (0..).take_while(|i| f64::from(*i) < 60.0 * seconds);
        frames
            .map(|_| {
                slip.frame();
                slip.slipping().unwrap()
            })
            .collect()
    }

    /// High and dry the winch holds what of boat and cradle leans down the ramp, `(m + M) g sin θ`. Let down, she floats off and the
    /// winch has the cradle's own weight in water left; hauled back up she sits on her blocks again, upright, as she did.
    #[test]
    fn she_is_launched_and_hauled_out() {
        let mut slip = Slipway::new();
        let lean = 0.125_f64.atan().sin();
        let steel = CRADLE + 6.0 * WHEEL[2];
        let dry = *run(&mut slip, 3.0).last().unwrap();
        println!("dry {dry:?}");
        assert!((dry.pull / ((8_000.0 + steel) * GRAVITY * lean) - 1.0).abs() < 0.03, "{dry:?}");
        assert!(dry.floats == 0.0 && dry.clear.abs() < 0.01 && dry.heel.abs() < 0.02, "{dry:?}");
        slip.act();
        let down = run(&mut slip, PAYS / WINCH[2] + 8.0);
        down.iter().step_by(60 * 8).for_each(|s| println!("{s:?}"));
        let deep = *down.last().unwrap();
        println!("deep {deep:?}");
        assert!(
            (deep.up - (START - PAYS)).abs() < 0.5 && deep.clear > 0.3 && (deep.floats - 1.0).abs() < 0.02,
            "{deep:?}"
        );
        // She still tugs at her painter.
        assert!((deep.pull / (steel * (1.0 - SEA / STEEL) * GRAVITY * lean) - 1.0).abs() < 0.2, "{deep:?}");
        slip.act();
        let up = run(&mut slip, PAYS / WINCH[2] + 3.0);
        up.iter().step_by(60 * 8).for_each(|s| println!("{s:?}"));
        let out = *up.last().unwrap();
        println!("out {out:?}");
        assert!((out.pull / dry.pull - 1.0).abs() < 0.03 && out.clear.abs() < 0.02 && out.heel.abs() < 0.02, "{out:?}");
        let hardest = up.iter().map(|s| s.pull).fold(0.0, f64::max);
        println!("hardest {hardest}");
        assert!(hardest < 1.4 * dry.pull, "{hardest}");
    }
}
