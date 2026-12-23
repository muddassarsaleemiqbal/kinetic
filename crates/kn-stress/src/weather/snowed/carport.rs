//! A light carport: a roof of 3.0 by 2.5 m held out over a car by one steel post, as they are sold for places with 20 cm of snow in a winter. The post is a hollow section of 60 mm and 2.3 mm. Its foot bends for
//! good at `W_pl f_y = (60³ − 55.4³) / 4 mm³ × 355 MPa = 4.08 kN·m`, which is 268 kg of roof and snow 1.55 m out. Once it leans, all that comes 2.6 m up moves out with it, and its moment grows faster than the
//! steel hardens. So it does not stop: it comes down on the car.

use kn_couple_weather::{Laden, Pad};
use kn_math::{DQuat, DVec3};
use kn_physics::{
    BodyDesc, BodyId, Ductility, JointDesc, JointId, JointKind, MassProperties, Material, Member, Pose, Section, Shape,
    World,
};
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, Meters};

/// The roof: along the car, thick and across it, m, and its mass, kg.
const ROOF: DVec3 = DVec3::new(2.5, 0.06, 3.0);
const MASS: f64 = 75.0;
/// The post's side and wall, m, and how high the roof's middle is over its foot and how far out from it, m.
const POST: [f64; 2] = [0.06, 0.0023];
const HIGH: f64 = 2.6;
const OUT: f64 = 1.55;

/// One carport.
pub(super) struct Carport {
    /// Its roof with its post, one body: its middle is the roof's.
    pub(super) roof: Laden,
    foot: JointId,
}

impl Carport {
    /// One whose post stands on `ground` at `(x, z)`, its roof out towards smaller `z`; none where the world refuses a part of it.
    pub(super) fn new(world: &mut World, ground: BodyId, [x, z]: [f64; 2]) -> Option<Self> {
        let at = Pose::at(DVec3::new(x, HIGH, z - OUT));
        let square = |a: f64, b: f64| KilogramMetersSquared::new(MASS * (a * a + b * b) / 12.0);
        let mass = MassProperties {
            mass: Kilograms::new(MASS),
            inertia: [square(ROOF.y, ROOF.z), square(ROOF.x, ROOF.z), square(ROOF.x, ROOF.y)],
            volume: CubicMeters::new(ROOF.x * ROOF.y * ROOF.z),
        };
        let desc = BodyDesc::dynamic(Shape::cuboid(ROOF), Material::ALUMINIUM, at).with_mass(mass);
        let body = world.add_body(&desc).ok()?;
        let foot = DVec3::new(x, 0.0, z);
        let under = world.pose(ground)?.inverse().transform_point(foot);
        // The member's own `x` is the post's length.
        let up = DQuat::from_rotation_arc(DVec3::X, DVec3::Y);
        let mut weld = JointDesc::new(JointKind::Fixed, under, at.inverse().transform_point(foot), DVec3::X);
        (weld.frame_parent, weld.frame_child) = (up, up);
        let [side, wall] = POST.map(Meters::new);
        let member = Member { section: Section::Box { height: side, width: side, wall }, material: Material::STEEL };
        let foot = world.add_joint(ground, body, &weld.with_member(member)).ok()?;
        if !world.set_joint_ductility(foot, Some(Ductility::S355)) {
            return None;
        }
        let pad =
            Pad { centre: DVec3::Y * (0.5 * ROOF.y), turn: DQuat::IDENTITY, size: [ROOF.x, ROOF.z].map(Meters::new) };
        Some(Self { roof: Laden::new(body, pad), foot })
    }

    /// How far its post leans, rad.
    pub(super) fn leans(&self, world: &World) -> f64 {
        world.pose(self.roof.body()).map_or(0.0, |p| (p.rotation * DVec3::Y).angle_between(DVec3::Y))
    }

    /// Whether it is on its way down: its post turns, or has torn off and the roof has not come to rest.
    pub(super) fn moves(&self, world: &World) -> bool {
        let falls = || world.velocity(self.roof.body()).is_some_and(|(v, w)| v.length() + w.length() > 0.05);
        world.is_yielding(self.foot) || world.is_broken(self.foot) && falls()
    }

    /// Its roof and its post, as long as that stands: how big and where.
    pub(super) fn parts(&self, world: &World) -> Vec<(DVec3, Pose)> {
        let Some(roof) = world.pose(self.roof.body()) else { return Vec::new() };
        // Just under the roof, so that no face of it lies in one of the roof's.
        let long = HIGH - 0.5 * ROOF.y - 0.01;
        let post = roof.transform_point(DVec3::new(0.0, 0.5 * long - HIGH, OUT));
        vec![(ROOF, roof), (DVec3::new(0.12, long, 0.12), Pose { position: post, ..roof })]
    }
}
