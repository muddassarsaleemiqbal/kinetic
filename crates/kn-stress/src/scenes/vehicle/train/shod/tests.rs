//! The road train on its tyres (#107), against the same train on `kn-implicit`'s compliant contacts, which scene I is
//! hashed on.

use kn_math::DVec3;

use super::Shod;
use crate::Stage;
use crate::composite::Part;
use crate::implicit::scene::ImplicitIsland;

/// The largest share of steel's ultimate strength a weld took, in the wheels' rims and in the chassis.
fn worst(train: &Shod, over: &mut [f64; 2]) {
    for b in &train.train.bodies {
        let most = &mut over[usize::from(b.chassis)];
        *most = most.max(b.worst);
    }
}

/// `steps` steps of the train on tyres: the worst welds in its rims and chassis at any check, and the most kinetic
/// energy it had.
fn run(steps: u32) -> (Shod, Stage, [f64; 2], f64) {
    let mut stage = Stage::new(crate::scenes::machine::coupled_world());
    let mut train = Shod::add(&mut stage, 1, DVec3::new(0.0, 0.0, -10.0)).unwrap();
    let (mut most, mut energy) = ([0.0; 2], 0.0_f64);
    for step in 0..steps {
        train.control(&mut stage, f64::from(step) / 240.0, step.into());
        worst(&train, &mut most);
        stage.step();
        energy = energy.max(stage.world.kinetic_energy().value());
    }
    (train, stage, most, energy)
}

/// The train laid on its tyres stands: 786 t with no more than 0.1 J in it, every tyre on the road under a quarter of a
/// wagon's weight to 0.1 %. Its worst weld is a chassis's, the same share of steel's strength as on `kn-implicit` to
/// 1 % (0.169), and its rims' welds take under 0.05, where the rigid cylinders' edge contacts put 0.54 to 0.80 on them.
#[test]
fn the_train_stands_on_its_tyres_with_its_welds_loaded_as_on_compliant_contacts() {
    let (train, stage, [rims, chassis], energy) = run(12);
    assert!(energy < 0.1, "{energy} J");
    let mass: f64 = train.train.bodies.iter().map(|b| b.group.mass).sum();
    let share = mass * stage.world.settings().g().value() / f64::from(u32::try_from(train.tyres.len()).unwrap());
    for (b, tyre) in &train.tyres {
        assert!((tyre.load().value() - share).abs() < 1e-3 * share, "wheel {b}: {} of {share}", tyre.load());
    }
    let mut scene = ImplicitIsland::build_train(1, DVec3::new(0.0, 0.0, -10.0), 1).unwrap();
    for _ in 0..12 {
        scene.step_once();
    }
    let there = scene.train().unwrap().most;
    assert!((chassis - there).abs() < 0.01 * there, "the chassis's {chassis} against {there}");
    assert!(rims < 0.05, "the rims' {rims}");
}

/// The reading #107 asks for, through both the scripted break-ups (2 s and 3 s): 760 steps.
#[test]
#[ignore = "760 steps of the whole train: ten minutes"]
fn the_train_on_tyres_takes_no_weld_past_a_quarter_of_its_strength_through_its_break_up() {
    let (train, stage, [rims, chassis], _) = run(760);
    println!("{}\nrims {rims}, chassis {chassis}", train.status(&stage));
    assert!(rims < 0.1 && chassis < 0.25, "rims {rims}, chassis {chassis}");
}
