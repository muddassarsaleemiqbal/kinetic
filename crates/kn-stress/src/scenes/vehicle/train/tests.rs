use kn_math::DVec3;
use kn_physics::{BodyLoad, Material, Section};
use kn_structure::{JointLoad, Scratch, Verdict};
use kn_units::Meters;

use super::super::groups::{local_loads, node_loads};
use super::{Train, is_lead};
use crate::Stage;

/// The largest difference over the largest load, forces and moments apart.
fn relative(a: &[JointLoad], b: &[JointLoad]) -> (f64, f64) {
    let big = |f: fn(&JointLoad) -> DVec3| b.iter().map(|l| f(l).length()).fold(0.0, f64::max);
    let diff = |f: fn(&JointLoad) -> DVec3| a.iter().zip(b).map(|(x, y)| (f(x) - f(y)).length()).fold(0.0, f64::max);
    (diff(|l| l.force) / big(|l| l.force), diff(|l| l.moment) / big(|l| l.moment))
}

/// Every chassis's check by its frame's table, on the train's own loads through its first steps (violent: issue
/// #59's start) and later, is the direct solve's: every weld's load to 1e-9 of the largest, the same largest
/// utilisation to 1e-9 and the same welds past ultimate, none missed.
#[test]
fn the_tables_checks_are_the_direct_solves() {
    let mut stage = Stage::new(crate::scenes::machine::coupled_world());
    let mut train = Train::add(&mut stage, 1, DVec3::new(0.0, 0.0, -10.0)).unwrap();
    let side = Meters::new(super::WELD_SIDE);
    let section = Section::Rectangle { y: side, z: side };
    let (mut screened, mut overloads, mut read, mut scratch) = (0, 0, Vec::new(), Scratch::default());
    for step in 0..40_u64 {
        let pull = DVec3::X * super::PULL * (f64::from(u32::try_from(step).unwrap()) / 480.0).min(1.0);
        let t = f64::from(u32::try_from(step).unwrap()) / 240.0;
        crate::composite::Part::control(&mut train, &mut stage, t, step);
        stage.step();
        if ![0, 1, 2, 3, 8, 20, 39].contains(&step) {
            continue;
        }
        let world = &stage.world;
        for (k, b) in train.bodies.iter().enumerate().filter(|(_, b)| b.chassis) {
            let (frame, Some(table)) = train.frames.frame(b.frame.unwrap()).unwrap() else { panic!("no table") };
            let (pose, (_, w)) = (world.pose(b.id).unwrap(), world.velocity(b.id).unwrap());
            world.body_loads(b.id, &mut read);
            if is_lead(k, train.leads) {
                read.push(BodyLoad { at: pose.position, force: pull, moment: DVec3::ZERO });
            }
            let turn = pose.rotation.inverse();
            let (omega, g) = (turn * w, turn * world.settings().gravity);
            let loads = table.at_ports(&local_loads(pose, &read));
            let c = table.coefficients(&loads, omega).unwrap_or_else(|| panic!("step {step}, body {k}: off its ports"));
            let (direct, _) = frame.member_loads(&node_loads(frame, &loads), (omega, g), &mut scratch);
            let (f, m) = relative(&table.loads(&c), &direct);
            assert!(f < 1e-9 && m < 1e-9, "step {step}, body {k}: force {f:.2e}, moment {m:.2e}");
            let us: Vec<f64> = direct.iter().map(|l| section.stress(l, &Material::STEEL).utilisation).collect();
            let peak = us.iter().copied().fold(0.0, f64::max);
            let past: Vec<usize> = (0..us.len()).filter(|&i| us[i] >= 1.0).collect();
            if let Verdict::Screened(check) = table.check(&c) {
                assert!(
                    (check.peak - peak).abs() <= 1e-9 * peak,
                    "step {step}, body {k}: {} against {peak}",
                    check.peak
                );
                assert_eq!(check.past, past, "step {step}, body {k}");
                screened += 1;
                overloads += past.len();
            }
        }
    }
    assert!(screened > 0);
    println!("{screened} checks screened, {overloads} overloads among them");
}

/// The train laid at rest on flat ground stays at rest: no step gives it more kinetic energy than a step's free fall
/// would, `½ M (g h)²` (655 J for its 786 t at 240 Hz); its wheels stand on the ground and its chassis on them. It
/// carried 44.7 kJ after its first step, its last wagons' wheels rising at 1.8 m/s (spike `train`; #59's start).
#[test]
fn the_train_laid_at_rest_stays_at_rest() {
    let mut stage = Stage::new(crate::scenes::machine::coupled_world());
    let train = Train::add(&mut stage, 1, DVec3::new(0.0, 0.0, -10.0)).unwrap();
    let mass: f64 = train.bodies.iter().map(|b| b.group.mass).sum();
    let g = stage.world.settings().g().value();
    let h = stage.world.settings().step.value();
    let fall = 0.5 * mass * (g * h) * (g * h);
    let mut worst = (0.0_f64, 0, 0);
    for step in 0..24 {
        stage.step();
        let energy = stage.world.kinetic_energy().value();
        if energy > worst.0 {
            let fastest = train
                .bodies
                .iter()
                .enumerate()
                .max_by(|a, b| {
                    let speed = |b: &super::Body| stage.world.velocity(b.id).map_or(0.0, |(v, _)| v.length());
                    speed(a.1).total_cmp(&speed(b.1))
                })
                .map_or(0, |(k, _)| k);
            worst = (energy, step, fastest);
        }
    }
    let (energy, step, body) = worst;
    let v = stage.world.velocity(train.bodies[body].id).unwrap();
    assert!(energy <= fall, "{energy:.0} J at step {step} against {fall:.0} J; body {body} at {v:?} now");
}

/// A body re-split by a break is checked within its watch's period after it (issue #93): the part deleted from the
/// first wagon and the row of welds broken across the eleventh wagon's rear end, both at step 4, leave three new
/// frames (the first wagon's, the eleventh's and the piece that came away), and each body on them is checked by step
/// 4 + [`kn_structure::SIXTY_HERTZ`]'s period. Its new frame was taken up 480 steps later, its welds unchecked till
/// then.
#[test]
fn a_body_re_split_by_a_break_is_checked_within_its_watchs_period() {
    let mut stage = Stage::new(crate::scenes::machine::coupled_world());
    let mut train = Train::add(&mut stage, 1, DVec3::new(0.0, 0.0, -10.0)).unwrap();
    let every = kn_structure::SIXTY_HERTZ.every;
    let mut before = Vec::new();
    for step in 0..=4 + every {
        // Both scripted events (2 s and 3 s) fire on step 4.
        let t = if step == 4 { 3.0 } else { f64::from(u32::try_from(step).unwrap()) / 240.0 };
        if step == 4 {
            before = train.bodies.iter().map(|b| b.frame).collect();
        }
        crate::composite::Part::control(&mut train, &mut stage, t, step);
        stage.step();
    }
    let split: Vec<usize> =
        (0..train.bodies.len()).filter(|&k| before.get(k).is_none_or(|f| *f != train.bodies[k].frame)).collect();
    assert_eq!(split.len(), 3, "the bodies re-split: {split:?}");
    for k in split {
        let b = &train.bodies[k];
        assert!(!stage.world.is_asleep(b.id), "body {k} asleep");
        assert_ne!(b.watch, kn_structure::Watch::default(), "body {k} unchecked {every} steps after its break");
    }
}

/// A re-split body's new frame is there at the next step, and its table and modes two frames after the split, on the step
/// they are due whatever the machine's speed (decisions §1352): till then its welds are solved for directly, and its modes
/// start at rest.
#[test]
fn a_re_split_bodys_table_and_modes_follow_its_frame() {
    let mut stage = Stage::new(crate::scenes::machine::coupled_world());
    let mut train = Train::add(&mut stage, 1, DVec3::new(0.0, 0.0, -10.0)).unwrap();
    for step in 0..=13_u64 {
        let t = if step == 4 { 2.0 } else { f64::from(u32::try_from(step).unwrap()) / 240.0 };
        crate::composite::Part::control(&mut train, &mut stage, t, step);
        stage.step();
        if step < 4 {
            continue;
        }
        let slot = train.bodies[0].frame.unwrap();
        let (frame, modes) = (train.frames.frame(slot), train.frames.modes(slot).len());
        let (built, table) = (frame.is_some(), frame.is_some_and(|(_, t)| t.is_some()));
        let want = if step == 4 {
            (false, false, 0)
        } else if step < 12 {
            (true, false, 0)
        } else {
            (true, true, 3)
        };
        assert_eq!((built, table, modes), want, "step {step}");
        if built {
            let response = train.bodies[0].motion.on(slot).unwrap();
            assert_eq!(response.len(), modes, "step {step}");
        }
    }
}
