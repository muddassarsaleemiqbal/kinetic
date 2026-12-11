//! A stiff hydraulic port on a light body (issue #61): round 8 put the crane's blow-up on its struts' coupling. A
//! strut alone, on a block and on a whole wheel station with its light rod, holds without gaining energy; the crane's
//! fault was the joint blocks' dependent rows (`kn-constraint`, `dense.rs`). These keep the coupling's part honest.

use kn_math::{DQuat, DVec3};
use kn_net::fluid::{Accumulator, Cylinder, HYDRAULIC_OIL, Orifice};
use kn_net::{Domain, Network};
use kn_physics::{BodyDesc, BodyId, JointFriction, JointId, JointKind, Material, Pose, Settings, Shape, World};
use kn_units::{CubicMeters, Meters, Newtons, Pascals, Seconds, SquareMeters};

use crate::rig::{Rig, along, cuboid, cylinder};
use crate::{Coupled, DT_COUPLED, Stage};

/// A strut's bore, rod and stroke, m.
const STRUT: (f64, f64, f64) = (0.12, 0.08, 0.3);

/// A hydropneumatic strut's circuit as round 8's crane axles had (`docs/decisions.md`, §23), on `joint`: the
/// cylinder's cap end through a 13 mm damping orifice to a 5 L accumulator charged to 40 bar, its rod end to a 1 L
/// one at 3 bar. Its chambers start at gauge zero and its accumulators empty: it holds no energy.
fn strut_circuit(joint: JointId) -> Coupled<f64> {
    let (bore, rod, stroke) = STRUT;
    let oil = HYDRAULIC_OIL;
    let mut c = Coupled::new(Network::<f64>::default());
    let (cap, gas, annulus) =
        (c.net.node(Domain::Hydraulic), c.net.node(Domain::Hydraulic), c.net.node(Domain::Hydraulic));
    let h = c.net.add(Cylinder::new(cap, annulus, Meters::new(bore), Meters::new(rod), Meters::new(stroke), oil));
    c.link(joint, h);
    c.net.add(Orifice::new(cap, gas, SquareMeters::new(1.4e-4), oil));
    c.net.add(Accumulator::new(gas, CubicMeters::new(5e-3), Pascals::from_bar(40.0)));
    c.net.add(Accumulator::new(annulus, CubicMeters::new(1e-3), Pascals::from_bar(3.0)));
    c
}

/// A shape's mass in steel or rubber, kg.
fn mass(shape: &Shape, material: Material) -> f64 {
    let volume = match *shape {
        Shape::Box { half_extents: e } => 8.0 * e.x * e.y * e.z,
        Shape::Cylinder { half_length, radius } => {
            core::f64::consts::PI * radius.value() * radius.value() * 2.0 * half_length.value()
        }
        _ => 0.0,
    };
    volume * material.density.value()
}

/// A world stepped with its strut's network for `seconds` at 240 Hz; the most mechanical energy its `bodies` (with
/// their masses) had above their start, `Σ ½ m v² + m g (y − y₀)` (rotation left out: a lower bound on what they
/// hold, which the start's zero bounds from above while nothing is gained), J; and the network's failed solves.
fn run(world: World, joint: JointId, bodies: &[(BodyId, f64)], seconds: f64) -> (f64, u32) {
    let mut stage = Stage::new(world, DT_COUPLED);
    stage.nets.push(strut_circuit(joint));
    let g = stage.world.settings().g().value();
    let height =
        |w: &World| -> f64 { bodies.iter().map(|&(b, m)| m * g * w.pose(b).map_or(0.0, |p| p.position.y)).sum() };
    let start = height(&stage.world);
    let mut most = f64::NEG_INFINITY;
    let steps = (seconds / DT_COUPLED).round();
    let mut k = 0.0;
    while k < steps {
        stage.step();
        let moving: f64 =
            bodies.iter().map(|&(b, m)| 0.5 * m * stage.world.velocity(b).map_or(0.0, |v| v.0.length_squared())).sum();
        let e = moving + height(&stage.world) - start;
        most = most.max(e);
        k += 1.0;
    }
    (most, stage.nets.iter().map(|c| c.failures + c.unconverged).sum())
}

/// The strut hanging a 500 kg steel block from a fixed frame on a vertical slider, released at rest at full bump.
fn block_world() -> (World, JointId, Vec<(BodyId, f64)>) {
    let mut world = World::new(Settings { step: Seconds::new(DT_COUPLED), substeps: 1, ..Settings::default() });
    let top = DVec3::new(0.0, 3.0, 0.0);
    let frame = world.add_body(&BodyDesc::fixed(cuboid(0.4, 0.2, 0.4), Material::STEEL, Pose::at(top))).unwrap();
    let mut rig = Rig::new(&mut world, 1);
    let side = (500.0 / Material::STEEL.density.value()).cbrt();
    let shape = cuboid(side, side, side);
    let block = rig.part(shape, Material::STEEL, top - DVec3::Y * 0.6, DQuat::IDENTITY).unwrap();
    let kind = JointKind::Slider { limits: Some([Meters::new(0.0), Meters::new(STRUT.2)]) };
    let joint = rig.joint(kind, frame, block, top - DVec3::Y * 0.3, -DVec3::Y).unwrap();
    (world, joint, vec![(block, mass(&shape, Material::STEEL))])
}

/// A crane's double-wishbone wheel station as round 8's axles had, on a fixed chassis with its wheel hanging clear:
/// lower and upper arms hinged to the chassis, a knuckle on a ball joint at each arm's end, a 1.2 m wheel on its hub, a
/// tie rod, and the strut from the chassis to the lower arm as a barrel and a rod (a 17 kg steel bar) on a slider
/// with its seals' friction, built at full bump. Released at rest.
fn station_world() -> (World, JointId, Vec<(BodyId, f64)>) {
    let mut world = World::new(Settings { step: Seconds::new(DT_COUPLED), substeps: 1, ..Settings::default() });
    let base = DVec3::new(0.0, 2.0, 0.0);
    let chassis_shape = cuboid(1.0, 1.1, 0.6);
    let at = base + DVec3::Y * 0.85;
    let chassis = world.add_body(&BodyDesc::fixed(chassis_shape, Material::STEEL, Pose::at(at))).unwrap();
    world.set_group(chassis, 1);
    let mut rig = Rig::new(&mut world, 1);
    let mut bodies = Vec::new();
    let mut part = |rig: &mut Rig<'_>, shape: Shape, material: Material, at: DVec3, turn: DQuat| {
        let b = rig.part(shape, material, at, turn).unwrap();
        bodies.push((b, mass(&shape, material)));
        b
    };
    let p = |y: f64, z: f64| base + DVec3::new(0.0, y, z);
    let id = DQuat::IDENTITY;
    let hinge = JointKind::Hinge { limits: None };
    let lower = part(&mut rig, cuboid(0.12, 0.1, 0.6), Material::STEEL, p(0.4, 0.6), id);
    rig.joint(hinge, chassis, lower, p(0.4, 0.3), DVec3::X).unwrap();
    let upper = part(&mut rig, cuboid(0.1, 0.08, 0.5), Material::STEEL, p(0.85, 0.65), id);
    rig.joint(hinge, chassis, upper, p(0.85, 0.4), DVec3::X).unwrap();
    let knuckle = part(&mut rig, cuboid(0.14, 0.55, 0.1), Material::STEEL, p(0.625, 0.95), id);
    rig.joint(JointKind::Ball, lower, knuckle, p(0.4, 0.9), DVec3::Z).unwrap();
    rig.joint(JointKind::Ball, knuckle, upper, p(0.85, 0.9), DVec3::Z).unwrap();
    let centre = p(0.6, 1.25);
    let wheel = part(&mut rig, cylinder(0.6, 0.35), Material::RUBBER, centre, along(DVec3::Z));
    rig.joint(hinge, knuckle, wheel, centre, DVec3::Z).unwrap();
    let (inner, outer) = (p(0.6, 0.35) + DVec3::X * 0.3, p(0.6, 0.9) + DVec3::X * 0.3);
    let tie = part(&mut rig, cylinder(0.02, 0.5), Material::STEEL, (inner + outer) * 0.5, along(DVec3::Z));
    rig.joint(JointKind::Ball, chassis, tie, inner, DVec3::Z).unwrap();
    rig.joint(JointKind::Ball, tie, knuckle, outer, DVec3::Z).unwrap();
    // The strut, from the chassis at its top to the lower arm.
    let (bore, rod, stroke) = STRUT;
    let (top, bottom) = (p(1.25, 0.45), p(0.45, 0.75));
    let length = (bottom - top).length();
    let u = (bottom - top).normalize();
    let barrel_shape = cylinder(bore / 2.0 + 0.01, 0.55 * length);
    let barrel = part(&mut rig, barrel_shape, Material::STEEL, top + u * 0.275 * length, along(u));
    let rod_body =
        part(&mut rig, cylinder(rod / 2.0, 0.55 * length), Material::STEEL, bottom - u * 0.275 * length, along(u));
    rig.joint(hinge, chassis, barrel, top, DVec3::X).unwrap();
    let kind = JointKind::Slider { limits: Some([Meters::new(0.0), Meters::new(stroke)]) };
    let friction = JointFriction { force: Newtons::new(300.0 * bore / 0.04), ..JointFriction::default() };
    let desc = rig.desc(kind, barrel, rod_body, top + u * 0.5 * length, u).unwrap().with_friction(friction);
    let slider = rig.add(barrel, rod_body, &desc).unwrap();
    rig.joint(hinge, rod_body, lower, bottom, DVec3::X).unwrap();
    (world, slider, bodies)
}

/// Issue #61: the block falls, the rod end's oil and gas stop it, and it bounces on that gas spring; it never gains
/// energy (tolerance 1 % of a 0.3 m fall's, 15 J).
#[test]
fn a_strut_hanging_a_block_gains_no_energy() {
    let (world, joint, bodies) = block_world();
    let (most, failed) = run(world, joint, &bodies, 4.0);
    assert!(most < 15.0, "gained {most} J above its start");
    assert_eq!(failed, 0);
}

/// Issue #61: the wheel station drops and bounces on its strut; it never gains energy (tolerance 15 J).
#[test]
fn a_wheel_station_on_a_stiff_strut_gains_no_energy() {
    let (world, joint, bodies) = station_world();
    let (most, failed) = run(world, joint, &bodies, 4.0);
    assert!(most < 15.0, "gained {most} J above its start");
    assert_eq!(failed, 0);
}
