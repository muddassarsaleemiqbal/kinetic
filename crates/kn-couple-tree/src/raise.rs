//! A tree's body: its stem in lengths, its crown's weight on them, on a ball in the ground.

use kn_math::{DMat3, DQuat, DVec3, det};
use kn_physics::{
    Assembly, BodyDesc, BodyId, ContactLayers, ExternalKind, ExternalRowId, JointDesc, JointId, JointKind, Material,
    Part, Parts, Pose, RowSide, Shape, World,
};
use kn_tree::Stem;
use kn_units::Meters;

use crate::touch::Touch;
use crate::tree::Tree;

/// The lengths a stem's taper is made of.
const LENGTHS: u32 = 4;
/// The roots' body under the ground, m, that holds the ball.
const PLATE: f64 = 0.4;

/// A tree with a body.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Raised {
    /// The tree, and how its own axes, its foot at their origin and its way up `y`, lie in that body's.
    pub body: BodyId,
    pub axes: Pose,
    /// Its roots' body and the ball it stands on.
    pub plate: BodyId,
    pub ball: JointId,
    /// The springs that hold it up.
    pub rows: [ExternalRowId; 2],
    /// Its inertia about its foot, kg·m².
    pub about: f64,
    /// What they hold, N·m about `x` and `z`.
    pub held: [f64; 2],
    /// What meets its stem.
    pub touches: Vec<Touch>,
    /// How many steps it has been still.
    pub still: u32,
    /// Whether it falls as a body among others.
    pub falls: bool,
    /// Whether its roots are past their most and it goes over the edge of their plate.
    #[serde(default)]
    pub tips: bool,
}

/// The lengths a stem's taper is made of between two heights over its foot: each a cylinder and how high its middle is.
pub(crate) fn lengths(stem: &Stem, [from, to]: [Meters; 2]) -> impl Iterator<Item = (Shape, f64)> {
    let stem = *stem;
    let low = from.value();
    let long = (to.value() - low) / f64::from(LENGTHS);
    (0..LENGTHS).map(move |n| {
        let middle = low + (f64::from(n) + 0.5) * long;
        let radius = det::max(0.5 * stem.width(Meters::new(middle)).value(), 0.006);
        // A butt with roots stands on a ball its own radius up: it ends there, or its rim would prop it up halfway down.
        let short = if n == 0 && low <= 0.0 { 0.5 * stem.foot.value() } else { 0.0 };
        let (middle, long) = (middle + 0.5 * short, long - short);
        (Shape::Cylinder { half_length: Meters::new(0.5 * long), radius: Meters::new(radius) }, middle)
    })
}

/// What stands or lies of a stem from `from` over its foot up, in axes of its own: its foot at the origin, its way up `y`.
pub(crate) fn timber(stem: &Stem, from: Meters) -> Option<Assembly> {
    let (low, tall) = (from.value(), stem.height.value());
    let upright = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
    let parts =
        lengths(stem, [from, stem.height]).map(|(shape, middle)| Part::new(shape, DVec3::Y * middle).turned(upright));
    let heft = stem.heft();
    // The stem from there up is a smaller tree's of the same taper; the crown is all above a break.
    let top = Stem { foot: stem.width(from), height: Meters::new(tall - low), ..*stem };
    let own = top.heft();
    let crown = Meters::new(tall * (1.0 - 0.5 * stem.species.wood().crown[0]));
    let (wood, leaves) = (own.stem.value(), heft.crown.value());
    let (first, second) = top.moments();
    let mass = wood + leaves;
    let centre = (wood * (low + first) + leaves * crown.value()) / mass;
    let about = |point: f64| {
        let r = low - point;
        wood * (second + 2.0 * r * first + r * r) + leaves * (crown.value() - point) * (crown.value() - point)
    };
    let wide = 0.5 * top.foot.value();
    let across = about(centre) + 0.25 * mass * wide * wide;
    let along = 0.5 * wood * wide * wide + leaves * wide * wide * 4.0;
    Some(Assembly {
        parts: Parts::new(parts.collect())?,
        mass: kn_units::Kilograms::new(mass),
        centre: DVec3::Y * centre,
        inertia: DMat3::from_diagonal(DVec3::new(across, det::min(along, across), across)),
    })
}

/// A stem's turn from upright by a lean, rad about the world's `x` and `z`.
pub(crate) fn turned(lean: [f64; 2]) -> DQuat {
    DQuat::from_scaled_axis(DVec3::new(lean[0], 0.0, lean[1]))
}

impl Raised {
    /// The tree raised as it stands: on a ball as high as its foot is thick, so that once down it lies on the ground.
    pub(crate) fn new(world: &mut World, tree: &Tree) -> Option<Self> {
        let (stem, foot) = (&tree.planted.stem, tree.planted.foot);
        let made = timber(stem, Meters::new(0.0))?;
        let ball = 0.5 * stem.foot.value();
        let pivot = foot + DVec3::Y * ball;
        let turn = turned(tree.anchorage.set);
        let pose = Pose::new(pivot - turn * (DVec3::Y * ball), turn);
        let like = BodyDesc::dynamic(Shape::cuboid(DVec3::ONE), Material::WOOD, pose);
        let (body, frame) = world.add_assembly(&made, &like).ok()?;
        world.set_contact_layers(body, ContactLayers { member: 0, touches: 0 });
        let own = |p: DVec3| frame.rotation.conjugate() * (p - frame.position);
        let plate = Shape::cuboid(DVec3::splat(PLATE));
        let plate = BodyDesc::fixed(plate, Material::WOOD, Pose::at(foot - DVec3::Y * PLATE));
        let plate = world.add_body(&plate).ok()?;
        world.set_contact_layers(plate, ContactLayers { member: 0, touches: 0 });
        let joint = JointDesc::new(JointKind::Ball, DVec3::Y * (PLATE + ball), own(DVec3::Y * ball), DVec3::X);
        let joint = world.add_joint(plate, body, &joint).ok()?;
        let held = ExternalKind::Compliant { stiffness: 1.0, damping: 0.0, position: 0.0, least: 0.0, most: 0.0 };
        let mut row = |axis: DVec3| {
            let side = [RowSide::Body { body, force: DVec3::ZERO, point: pivot, moment: axis }];
            world.add_external_row(&side, held).ok()
        };
        let rows = [row(DVec3::X)?, row(DVec3::Z)?];
        let centre = made.centre.y;
        Some(Self {
            body,
            axes: frame.inverse(),
            plate,
            ball: joint,
            rows,
            about: made.inertia.x_axis.x + made.mass.value() * centre * centre,
            held: [0.0; 2],
            touches: Vec::new(),
            still: 0,
            falls: false,
            tips: false,
        })
    }

    /// How far it leans, rad about the world's `x` and `z`; none where its body is gone.
    pub(crate) fn lean(&self, world: &World) -> Option<[f64; 2]> {
        let up = world.pose(self.body)?.rotation * (self.axes.rotation * DVec3::Y);
        let side = det::hypot(up.x, up.z);
        if side <= 0.0 {
            return Some([0.0; 2]);
        }
        let angle = det::atan2(side, up.y);
        // From `y` to `up` it turns about `y × up`.
        Some([up.z / side * angle, -up.x / side * angle])
    }

    /// From here on it falls as a body among others.
    pub(crate) fn fall(&mut self, world: &mut World) {
        if !self.falls {
            self.falls = true;
            world.set_contact_layers(self.body, ContactLayers::DEFAULT);
            self.let_go(world);
        }
    }

    /// From here on it goes over the far edge of its root plate, `reach` from its foot, and no longer over the foot: that comes up with the plate.
    pub(crate) fn tip(&mut self, world: &mut World, reach: Meters) {
        if core::mem::replace(&mut self.tips, true) {
            return;
        }
        let (Some(at), Some(pose), Some(way)) = (world.pose(self.body), world.pose(self.plate), self.goes(world))
        else {
            return;
        };
        let foot = at.transform_point(self.axes.position);
        let edge = DVec3::new(foot.x, pose.position.y + PLATE, foot.z) + way * reach.value();
        let own = |p: Pose| p.rotation.conjugate() * (edge - p.position);
        let joint = JointDesc::new(JointKind::Ball, own(pose), own(at), DVec3::X);
        if let Ok(joint) = world.add_joint(self.plate, self.body, &joint) {
            let _ = world.break_joint_now(self.ball);
            self.ball = joint;
        }
    }

    /// The level way it leans; none while it stands upright.
    pub(crate) fn goes(&self, world: &World) -> Option<DVec3> {
        let up = world.pose(self.body)?.rotation * (self.axes.rotation * DVec3::Y);
        DVec3::new(up.x, 0.0, up.z).try_normalize()
    }

    /// Takes its body and all that holds it out of the world.
    pub(crate) fn put_away(&mut self, world: &mut World) {
        self.let_go(world);
        for row in self.rows {
            let _ = world.remove_external_row(row);
        }
        let _ = world.remove_body(self.body);
        let _ = world.remove_body(self.plate);
    }
}
