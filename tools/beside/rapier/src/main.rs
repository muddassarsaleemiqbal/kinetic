//! Rapier (Apache-2.0). As it comes: 60 steps a second and `IntegrationParameters::default`, 4 solver iterations, which
//! are its substeps. Its joints are solved with the contacts unless `multibody=1`, which joins what can be joined into
//! trees; a joint that would close a loop stays with the contacts.

#[path = "../../scene.rs"]
mod scene;

use rapier3d::prelude::*;
use scene::{Form, Options, Scene};

fn vector([x, y, z]: [f64; 3]) -> Vector {
    #[expect(clippy::cast_possible_truncation, reason = "Rapier computes in single precision")]
    Vector::new(x as f32, y as f32, z as f32)
}

fn main() {
    let options = Options::read();
    let s = Scene::read(options.text("scene"));
    let hz = options.count("hz", 60).max(60);
    let mut world = PhysicsWorld::new();
    world.gravity = vector(s.gravity);
    world.integration_parameters.dt = 1.0 / hz as f32;
    if options.count("substeps", 0) > 0 {
        world.integration_parameters.num_solver_iterations = options.count("substeps", 4);
    }
    if options.count("iters", 0) > 0 {
        world.integration_parameters.num_internal_pgs_iterations = options.count("iters", 1);
    }
    // Its own contacts are 30 Hz, and twice that against a fixed body.
    if options.count("stiff", 0) > 0 {
        let stiff = options.number("stiff", 30.0) as f32;
        world.integration_parameters.contact_softness.natural_frequency = stiff;
        world.integration_parameters.static_contact_softness.natural_frequency = 2.0 * stiff;
    }
    world.configure_thread_pool(options.count("threads", 1)).expect("a pool");
    let handles: Vec<_> = s
        .bodies
        .iter()
        .map(|b| {
            let [x, y, z, w] = b.turn.map(|c| c as f32);
            let builder = if b.dynamic { RigidBodyBuilder::dynamic() } else { RigidBodyBuilder::fixed() };
            let pose = Pose::from_parts(vector(b.place), Rotation::from_xyzw(x, y, z, w));
            let body = builder
                .pose(pose)
                .linvel(vector(b.velocity))
                .angvel(vector(b.spin))
                .can_sleep(options.count("sleep", 1) != 0);
            let shape = match &b.form {
                Form::Cuboid([x, y, z]) => ColliderBuilder::cuboid(*x as f32, *y as f32, *z as f32),
                Form::Ball(r) => ColliderBuilder::ball(*r as f32),
                Form::Wedge([hx, hy, hz], taper) => {
                    let (wide, narrow) = (2.0 * hx, 2.0 * (hx - taper));
                    let rise = 2.0 * hy * (wide + 2.0 * narrow) / (3.0 * (wide + narrow)) - hy;
                    let mut points = Vec::new();
                    for z in [-hz, *hz] {
                        for side in [-1.0, 1.0] {
                            points.push(vector([side * hx, -hy - rise, z]));
                            points.push(vector([side * (hx - taper), hy - rise, z]));
                        }
                    }
                    ColliderBuilder::convex_hull(&points).expect("a wedge")
                }
                Form::Hull(points) => {
                    let points: Vec<_> = points.iter().map(|p| vector(*p)).collect();
                    ColliderBuilder::convex_hull(&points).expect("a hull")
                }
            };
            // What is in a group meets everything but the group, as its own joint grid example has it.
            let groups = match b.group {
                0 => InteractionGroups::all(),
                g => {
                    let own = Group::from_bits_truncate(1 << (g % 32));
                    InteractionGroups::new(own, !own, InteractionTestMode::And)
                }
            };
            let shape = shape.density(b.density as f32).friction(b.friction as f32).collision_groups(groups);
            world.insert(body, shape).0
        })
        .collect();
    let mut looped = 0;
    for j in &s.joints {
        let (pa, pb) = (*world.bodies[handles[j.a]].position(), *world.bodies[handles[j.b]].position());
        let (at, axis) = (vector(j.at), vector(j.axis));
        let (a, b) = (pa.inverse_transform_point(at), pb.inverse_transform_point(at));
        let joint: GenericJoint = if j.hinge {
            RevoluteJointBuilder::new(axis).local_anchor1(a).local_anchor2(b).contacts_enabled(false).build().into()
        } else {
            SphericalJointBuilder::new().local_anchor1(a).local_anchor2(b).contacts_enabled(false).build().into()
        };
        let tree = options.count("multibody", 0) != 0;
        if !tree || world.insert_multibody_joint(handles[j.a], handles[j.b], joint).is_none() {
            looped += 1;
            world.insert_impulse_joint(handles[j.a], handles[j.b], joint);
        }
    }
    if options.count("multibody", 0) != 0 {
        eprintln!("{looped} of {} joints close loops", s.joints.len());
    }
    scene::run(
        &s,
        &options,
        &mut world,
        |w| {
            for _ in 0..hz / 60 {
                w.step();
            }
        },
        |w, i| {
            let b = &w.bodies[handles[i]];
            let (x, q, v, spin) = (b.translation(), b.rotation(), b.linvel(), b.angvel());
            [x.x, x.y, x.z, q.x, q.y, q.z, q.w, v.x, v.y, v.z, spin.x, spin.y, spin.z].map(f64::from)
        },
    );
}
