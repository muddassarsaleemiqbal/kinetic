//! Kinetic. As it comes: 240 steps a second of one substep, contacts found at every step, as every game world is made
//! (`kn_physics::Settings::default`); a loose pile finds them once a frame (`detect=4`), as scenes G and H do.

#[path = "../../scene.rs"]
mod scene;

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, JointDesc, JointKind, Material, Pose, Settings, Shape, World};
use kn_units::{KilogramsPerCubicMeter, Meters, Seconds};
use scene::{Form, Options, Scene};

#[global_allocator]
static ALLOCATOR: mimalloc::MiMalloc = mimalloc::MiMalloc;

fn main() {
    let options = Options::read();
    let s = Scene::read(options.text("scene"));
    rayon_threads(options.count("threads", 1));
    let own = Settings::default();
    let hz = options.count("hz", 240).max(60);
    let mut world = World::new(Settings {
        gravity: DVec3::from_array(s.gravity),
        step: Seconds::new(1.0 / f64::from(u32::try_from(hz).unwrap_or(240))),
        substeps: options.count("substeps", own.substeps),
        detect_steps: options.count("detect", own.detect_steps),
        contact_sweeps: options.count("iters", own.contact_sweeps),
        bias_sweeps: options.count("iters", own.bias_sweeps),
        contact_hertz: options.number("stiff", own.contact_hertz),
        ..own
    });
    // What a machine's scene turns on: the solver for whole machines, for those of a world that it fits.
    world.set_machine_solver(options.count("machine", 0) != 0);
    let ids: Vec<_> = s
        .bodies
        .iter()
        .map(|b| {
            let shape = match &b.form {
                Form::Cuboid(half) => Shape::Box { half_extents: DVec3::from_array(*half) },
                Form::Ball(r) => Shape::Sphere { radius: Meters::new(*r) },
                Form::Wedge(half, taper) => {
                    Shape::Wedge { half_extents: DVec3::from_array(*half), taper: Meters::new(*taper) }
                }
                Form::Hull(_) => panic!("Kinetic has no hull of any points"),
            };
            let of = Material {
                density: KilogramsPerCubicMeter::new(b.density),
                friction: b.friction,
                ..Material::CONCRETE
            };
            let pose = Pose::new(DVec3::from_array(b.place), DQuat::from_array(b.turn));
            let mut desc =
                if b.dynamic { BodyDesc::dynamic(shape, of, pose) } else { BodyDesc::fixed(shape, of, pose) };
            desc.velocity = DVec3::from_array(b.velocity);
            desc.angular_velocity = DVec3::from_array(b.spin);
            let id = world.add_body(&desc).expect("a body");
            if b.group > 0 {
                world.set_group(id, b.group);
            }
            id
        })
        .collect();
    for j in &s.joints {
        let (parent, child) = (ids[j.a], ids[j.b]);
        let kind = if j.hinge { JointKind::Hinge { limits: None } } else { JointKind::Ball };
        let (at, axis) = (DVec3::from_array(j.at), DVec3::from_array(j.axis));
        let (pp, pc) = (world.pose(parent).expect("a pose"), world.pose(child).expect("a pose"));
        let frame = DQuat::from_rotation_arc(DVec3::X, axis.normalize());
        let mut desc = JointDesc::new(kind, DVec3::ZERO, DVec3::ZERO, DVec3::X);
        desc.anchor_parent = pp.inverse().transform_point(at);
        desc.frame_parent = pp.rotation.inverse() * frame;
        desc.anchor_child = pc.inverse().transform_point(at);
        desc.frame_child = pc.rotation.inverse() * frame;
        world.add_joint(parent, child, &desc).expect("a joint");
    }
    let loud = options.count("loud", 0) != 0;
    scene::run(
        &s,
        &options,
        &mut world,
        |w| {
            for _ in 0..hz / 60 {
                w.step();
                if loud {
                    eprintln!(
                        "{:?} bodies, awake, contacts; {} substeps; machine solver {}, refused {:?}",
                        w.counts(),
                        w.substeps_last(),
                        w.on_machine_solver(),
                        w.machine_refusal()
                    );
                }
            }
        },
        |w, i| {
            let (p, (v, spin)) = (w.pose(ids[i]).expect("a pose"), w.velocity(ids[i]).unwrap_or_default());
            let (x, q) = (p.position, p.rotation);
            [x.x, x.y, x.z, q.x, q.y, q.z, q.w, v.x, v.y, v.z, spin.x, spin.y, spin.z]
        },
    );
    #[cfg(feature = "profile")]
    {
        let n = s.frames as f64;
        for (name, ms, calls) in kn_math::profile::take() {
            eprintln!("{name:22} {:9.3} ms/frame {:8.1} calls/frame", ms / n, f64::from(calls) / n);
        }
        for (name, sum, _) in kn_math::profile::take_counts() {
            if !name.contains("split by tree") {
                eprintln!("{name:22} {:9.1} /frame", sum as f64 / n);
            }
        }
        eprintln!("counts {:?}", world.counts());
    }
}

/// The pool's size is read from the environment by whoever starts it, so this only checks that it was given.
fn rayon_threads(threads: usize) {
    let given = std::env::var("RAYON_NUM_THREADS").ok().and_then(|n| n.parse().ok());
    assert_eq!(given, Some(threads), "set RAYON_NUM_THREADS to the threads asked for");
}
