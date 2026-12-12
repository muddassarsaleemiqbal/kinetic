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
