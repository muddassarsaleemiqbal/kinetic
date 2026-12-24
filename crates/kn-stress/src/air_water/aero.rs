//! The wind on what a ship has built above its deck: the superstructure's skin cut into the design's 256
//! `AeroPanel`s (`air-water.md` §5.1), loaded by `kn_aero_surface::Shape::loads` (Hoerner's bluff-body pressures and
//! Prandtl–Schlichting's skin friction), and the load put on the body that carries it.

use kn_aero_surface::{Flow, Panel, Shape, Wrench};
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyId, Burden, World};
use kn_units::{KilogramsPerCubicMeter, Meters, PascalSeconds};

/// Air's density at sea level, kg/m³ (ISA).
const AIR: f64 = 1.225;
/// Air's dynamic viscosity at 15 °C, Pa·s (ISA).
const AIR_VISCOSITY: f64 = 1.789_4e-5;
/// The radius the superstructure's edges are rounded to, m: sharp-edged steel.
const EDGE: f64 = 0.05;

/// A box of `size` centred on `centre` as panels: its two sides 8 × 4, its two ends 8 × 4 and its top 16 × 8, 256
/// in all; its underside, welded to the deck, carries no wind.
#[must_use]
pub fn superstructure(centre: DVec3, size: DVec3) -> Shape {
    let h = size / 2.0;
    let mut panels = Vec::new();
    // Each face: its outward normal, its two half-extent directions, and its cells along them.
    let faces = [
        (DVec3::Z, DVec3::X * h.x, DVec3::Y * h.y, [8_u32, 4]),
        (-DVec3::Z, DVec3::X * h.x, DVec3::Y * h.y, [8, 4]),
        (DVec3::X, DVec3::Z * h.z, DVec3::Y * h.y, [8, 4]),
        (-DVec3::X, DVec3::Z * h.z, DVec3::Y * h.y, [8, 4]),
        (DVec3::Y, DVec3::X * h.x, DVec3::Z * h.z, [16, 8]),
    ];
    for (normal, u, v, [nu, nv]) in faces {
        let face = centre + normal * (normal.abs().dot(h));
        let (du, dv) = (u / f64::from(nu), v / f64::from(nv));
        for j in 0..nv {
            for i in 0..nu {
                let (s, t) = (2.0 * f64::from(i) + 1.0 - f64::from(nu), 2.0 * f64::from(j) + 1.0 - f64::from(nv));
                panels.push(Panel {
                    centroid: face + du * s + dv * t,
                    normal,
                    half: [du, dv],
                    edge: Meters::new(EDGE),
                    porosity: 0.0,
                });
            }
        }
    }
    Shape { panels, ..Shape::default() }
}

/// Puts `wind` (world frame, m/s) on `shape`, carried by `body` with its centre of mass at its origin: the air
/// relative to the body in its own axes, the load back in the world's.
pub fn blow(world: &mut World, body: BodyId, shape: &Shape, wind: DVec3) {
    let air = (KilogramsPerCubicMeter::new(AIR), PascalSeconds::new(AIR_VISCOSITY));
    blow_in(world, body, shape, (wind, air.0, air.1));
}

/// [`blow`] in air of the given density and viscosity.
pub fn blow_in(world: &mut World, body: BodyId, shape: &Shape, air: (DVec3, KilogramsPerCubicMeter, PascalSeconds)) {
    blow_through(world, body, shape, air, &|_| DVec3::ZERO);
}

/// [`blow_in`] with `field` added to the wind at each of the shape's panels: a velocity, m/s, at a point, both the world's
/// axes, a rotor's wash.
pub fn blow_through(
    world: &mut impl Burden,
    body: BodyId,
    shape: &Shape,
    (wind, density, viscosity): (DVec3, KilogramsPerCubicMeter, PascalSeconds),
    field: &dyn Fn(DVec3) -> DVec3,
) {
    let (Some(pose), Some((v, w))) = (world.pose(body), world.velocity(body)) else { return };
    let back = pose.rotation.inverse();
    let flow = Flow { air: back * (wind - v), spin: back * w, density, viscosity };
    let load = shape.loads_in(&flow, None, &|at| back * field(pose.transform_point(at)), None);
    apply(world, body, (pose.position, pose.rotation), load);
}

/// Puts a wrench given in the body's axes about its origin on `body` at `(position, rotation)`: its force through the
/// origin, and its moment as a couple of two equal and opposite forces a metre apart across it.
fn apply(world: &mut impl Burden, body: BodyId, (position, rotation): (DVec3, DQuat), load: Wrench) {
    let force = rotation * load.force;
    world.apply_force(body, force, position);
    let moment = rotation * load.moment;
    if moment.length_squared() > 0.0 {
        let arm = moment.normalize().any_orthonormal_vector();
        let push = moment.cross(arm);
        world.apply_force(body, push, position + arm);
        world.apply_force(body, -push, position);
    }
}
