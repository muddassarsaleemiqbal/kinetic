//! What the superstructure carries besides its boom and winches: the counterweight on its lifting cylinder, and the
//! operator's cab, which tilts back on a cylinder so its driver can watch a load high on the boom (all-terrain cranes'
//! cabs tilt back about 20°: Liebherr LTM 1300-6.2 and Grove GMK6300L data sheets).

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, BodyId, JointKind, MassProperties, Material, Pose};
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, Radians};

use super::frame::{pinned, ram};
use super::spec::Act;
use crate::rig::{Rig, cuboid};

/// The counterweight, 20.7 t of steel 1 m by 1.2 m by 2.2 m on the superstructure's back, raised and lowered on its
/// lifting cylinder (it rests on the deck at the cylinder's stop). An all-terrain crane's counterweight is lowered onto
/// its carrier for the road and lifted back by such cylinders. One slider here: the real crane's two lift in parallel,
/// and two sliders between the same two bodies would be dependent rows. A 250 mm bore holds it at 41 bar.
pub(super) fn counterweight(rig: &mut Rig<'_>, acts: &mut Vec<Act>, upper: BodyId, origin: DVec3) -> Option<()> {
    let at = origin + DVec3::new(-0.5, 3.05, 0.0);
    let weight = rig.part(cuboid(1.0, 1.2, 2.2), Material::STEEL, at, DQuat::IDENTITY)?;
    ram(rig, acts, (upper, weight), (origin + DVec3::new(-0.5, 2.45, 0.0), DVec3::Y), (0.25, 0.16, 0.6, 5.0))
}

/// A closed steel box of outer size `size` and walls `wall` thick: its outline's solid less its hollow's, each
/// moment `m (a² + b²) / 12` about the same centre (Meriam & Kraige, *Dynamics*, table D/4).
fn shell(size: DVec3, wall: f64) -> MassProperties {
    let rho = Material::STEEL.density.value();
    let hollow = size - DVec3::splat(2.0 * wall);
    let solid = |s: DVec3| {
        let m = rho * s.x * s.y * s.z;
        (m, [s.y * s.y + s.z * s.z, s.x * s.x + s.z * s.z, s.x * s.x + s.y * s.y].map(|q| m * q / 12.0))
    };
    let ((mo, io), (mi, ih)) = (solid(size), solid(hollow));
    MassProperties {
        mass: Kilograms::new(mo - mi),
        inertia: [io[0] - ih[0], io[1] - ih[1], io[2] - ih[2]].map(KilogramMetersSquared::new),
        volume: CubicMeters::new(size.x * size.y * size.z - hollow.x * hollow.y * hollow.z),
    }
}

/// The cab beside the boom on the superstructure's left: a 4 mm steel shell 1.4 m long, 1.5 m high and 0.85 m wide
/// (287 kg), hinged about z at its rear lower edge on a lug of its bracket, which is welded to the superstructure's side
/// clear of the carrier below (the slew's sweep), and tilted back up to 0.3 rad by a 50 mm cylinder from the bracket's
/// top to the cab's floor (2 kN·m on a 0.23 m lever: 45 bar).
pub(super) fn cab(rig: &mut Rig<'_>, acts: &mut Vec<Act>, upper: BodyId, origin: DVec3) -> Option<()> {
    let o = |x: f64, y: f64, z: f64| origin + DVec3::new(x, y, z);
    let id = DQuat::IDENTITY;
    let bracket = rig.part(cuboid(1.5, 0.06, 0.9), Material::STEEL, o(2.25, 1.91, -1.55), id)?;
    rig.joint(JointKind::Fixed, upper, bracket, o(2.25, 1.91, -1.1), DVec3::X)?;
    let lug = rig.part(cuboid(0.1, 0.19, 0.3), Material::STEEL, o(1.55, 2.035, -1.55), id)?;
    rig.joint(JointKind::Fixed, bracket, lug, o(1.55, 1.94, -1.55), DVec3::X)?;
    let size = DVec3::new(1.4, 1.5, 0.85);
    let pose = Pose::new(o(2.25, 2.88, -1.55), id);
    let desc = BodyDesc::dynamic(cuboid(size.x, size.y, size.z), Material::STEEL, pose).with_mass(shell(size, 0.004));
    let cab = rig.world.add_body(&desc).ok()?;
    rig.world.set_group(cab, rig.group);
    let tilt = JointKind::Hinge { limits: Some([Radians::new(0.0), Radians::new(0.35)]) };
    rig.joint(tilt, lug, cab, o(1.55, 2.13, -1.55), DVec3::Z)?;
    let tilt_pins = (o(1.75, 1.94, -1.55), o(2.6, 2.13, -1.55), DVec3::Z);
    pinned(rig, acts, (bracket, cab), tilt_pins, (0.05, 0.03, 0.055, 4.0), 0.0)
}
