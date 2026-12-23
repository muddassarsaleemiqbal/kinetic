//! A tandem disc harrow in the plough's place on the hitch (`docs/catalogue/farm.md`, Soil disc; `docs/decisions.md` §985): two gangs in front that turn the ground outward and two behind that turn
//! it back in, so that each pair's push to the side comes to nothing. Its weight alone holds it in, the lift let right down: how deep it goes is what that weight and the angle its gangs are set at
//! make of the ground.

use kn_couple_terrain::Discs;
use kn_math::{DMat3, DQuat, DVec3};
use kn_physics::{
    Assembly, BodyId, ExternalKind, ExternalRowId, JointDesc, JointKind, Part, Parts, Pose, RowSide, Shape, World,
};
use kn_terrain_tool::Disc;
use kn_units::{Kilograms, Meters};

use crate::traction::crawler::body;

/// The blades of a gang and the way from one to the next, m: 230 mm, as makers space 560 mm blades (R. A. Kepner, R. Bainer and E. L. Barger, *Principles of Farm Machinery*, 3rd ed., 1978, ch. 7).
const BLADES: u32 = 6;
const PITCH: f64 = 0.23;
/// A gang's mass, kg: six 7 kg blades of 5 mm steel on a square shaft with their spools; and how thick its blades are drawn and its shaft is, m.
pub(super) const GANG: f64 = 80.0;
const BLADE: f64 = 0.012;
const SHAFT: f64 = 0.04;
/// The harrow's frame, m, and its centre at work in the tractor's frame from the ground under the rear axle. The whole weighs what the plough does, some 60 kg a blade, in the middle of the 40 to 90 that
/// makers give mounted and trailed ones of this blade.
pub(super) const FRAME: DVec3 = DVec3::new(1.9, 0.12, 2.4);
pub(super) const CENTRE: DVec3 = DVec3::new(-3.75, 0.72, 0.0);
/// How far before and behind that centre its two rows of gangs stand, m, and how deep they are built.
const ROWS: f64 = 0.8;
pub(super) const BUILT: f64 = 0.1;

/// What a seized bearing holds its shaft with, N·m: past any the soil turns it with.
const SEIZED: f64 = 1.0e5;

/// One gang: its discs, and its bearing's row on its hinge.
#[derive(serde::Serialize, serde::Deserialize)]
pub(super) struct Gang {
    pub(super) discs: Discs,
    bearing: ExternalRowId,
}

impl Gang {
    /// Seizes its bearing: its discs are dragged through from now on. False where the world refused.
    pub(super) fn seize(&self, world: &mut World) -> bool {
        world.set_external_row(self.bearing, ExternalKind::Bounded { cap: SEIZED, slope: 0.0, rate: 0.0 })
    }
}

/// The frame's own parts from its middle, m: two rails, a beam over each row of gangs with a hanger down to each gang, and the drawbar out to its pins at
/// `eye`, with a mast so `high` over them. Between them its discs are seen.
pub(super) fn frame(eye: DVec3, high: f64) -> Vec<Part> {
    let bar = |size: [f64; 3], at: [f64; 3]| Part::new(Shape::cuboid(DVec3::from_array(size)), DVec3::from_array(at));
    let mut out = vec![
        bar([1.9, 0.10, 0.09], [0.0, 0.0, -0.5]),
        bar([1.9, 0.10, 0.09], [0.0, 0.0, 0.5]),
        bar([eye.x - ROWS, 0.08, 0.12], [0.5 * (eye.x + ROWS), 0.5 * eye.y, 0.0]),
        bar([0.07, high, 0.09], [eye.x, eye.y + 0.5 * high, 0.0]),
    ];
    for x in [-ROWS, ROWS] {
        out.push(bar([0.11, 0.12, 2.5], [x, 0.0, 0.0]));
        out.extend([-0.75, 0.75].map(|z| bar([0.06, 0.4, 0.05], [x, -0.24, z])));
    }
    out
}

/// The four gangs under `frame`, whose centre stands at `centre` in the tractor's frame `tractor`, over ground at `ground` there, numbered on from `first` in the terrain's commits: front left and
/// right, rear left and right.
pub(super) fn hang(
    world: &mut World,
    (frame, centre, tractor): (BodyId, DVec3, Pose),
    ground: f64,
    (first, group): (u32, u32),
) -> Option<Vec<Gang>> {
    let blade = Disc::HARROW;
    let radius = blade.radius;
    let long = f64::from(BLADES) * PITCH;
    let mut out = Vec::new();
    let free = ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };
    // Rear blades run between the front ones' furrows.
    let rows = [(ROWS, 1.0, 0.0), (-ROWS, -1.0, 0.5 * PITCH)];
    for (n, ((ahead, out_ward, off), side)) in
        (first..).zip(rows.into_iter().flat_map(|row| [-1.0, 1.0].map(|side| (row, side))))
    {
        let axle = DQuat::from_rotation_y(out_ward * side * blade.angle.value());
        let at = DVec3::new(centre.x + ahead, ground + radius.value() - BUILT, side * 0.5 * long + off);
        let pose = tractor.compose(&Pose::new(at, axle));
        let round = 0.5 * GANG * radius.value() * radius.value();
        let across = 0.5 * round + GANG * long * long / 12.0;
        let made = body(world, (GANG, DVec3::new(0.1, 0.1, long)), [across, across, round], pose, group)?;
        let along = DQuat::from_rotation_y(core::f64::consts::FRAC_PI_2);
        let drum = |wide: f64, radius: Meters, z: f64| {
            Part::new(Shape::Cylinder { half_length: Meters::new(0.5 * wide), radius }, DVec3::Z * z).turned(along)
        };
        let mut parts = vec![drum(long, Meters::new(0.5 * SHAFT), 0.0)];
        parts.extend((0..BLADES).map(|i| drum(BLADE, radius, (f64::from(i) + 0.5) * PITCH - 0.5 * long)));
        let whole = Assembly {
            parts: Parts::new(parts)?,
            mass: Kilograms::new(GANG),
            centre: DVec3::ZERO,
            inertia: DMat3::from_diagonal(DVec3::new(across, across, round)),
        };
        if !world.reshape(made, &whole) {
            return None;
        }
        // The hinge turns about the shaft, which lies turned in the frame.
        let mut hub = JointDesc::new(JointKind::Hinge { limits: None }, at - centre, DVec3::ZERO, DVec3::Z);
        hub.frame_parent = axle * hub.frame_child;
        let hub = world.add_joint(frame, made, &hub).ok()?;
        let bearing = world.add_external_row(&[RowSide::Joint { joint: hub, j: DVec3::X }], free).ok()?;
        let gang = (at - centre, axle * DVec3::Z);
        let discs = Discs::new(world, (frame, made, n), gang, blade, (BLADES, Meters::new(PITCH))).ok()?;
        out.push(Gang { discs, bearing });
    }
    Some(out)
}
