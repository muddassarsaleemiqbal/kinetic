//! A spinning steel bar's landing, at the default settings against a reference of sixteen substeps a step (decisions
//! §64): the step is split where a body in contact turns more than `MAX_TURN` a substep, because its contacts' rows
//! are taken at the substep's start; with no split the bar's landing keeps about 38 % more of its energy than the
//! reference. The landing is also on a plate that the bar is lighter than and on one that is lighter than the bar,
//! where a split for the bar alone meets a body that is not split; and each again with four boxes resting far off, so
//! that the bar and the plate take their finer substeps alone and the boxes step once (`kn-constraint`,
//! `lone/multirate.rs`).

use kn_math::{DQuat, DVec3};
use kn_units::KilogramsPerCubicMeter;

use super::ground;
use crate::{BodyDesc, Material, Pose, Settings, Shape, World};

/// Spin phases the bar is dropped at: a landing's energy depends on the angle the bar meets the ground at, so a single
/// drop compares chance against chance; their mean is what the substeps decide.
const PHASES: u32 = 12;

/// The bar's kinetic energy kept 0.175 s after it is dropped, past its first impact and before its second, as a
/// share of its energy at the drop: a 0.3 × 0.1 × 0.1 m steel bar, its centre 0.25 m above the ground (or `plate`'s
/// top: a 1 m square, 50 mm plate of that mass resting on it), turning end over end at 100 rad/s at `phase` and
/// moving at 1 m/s sideways; with `crowd`, four 0.2 m steel boxes rest on the ground 7 m away.
fn kept(substeps: usize, plate: Option<f64>, crowd: bool, phase: f64) -> f64 {
    let mut w = World::new(Settings { substeps, ..Settings::default() });
    ground(&mut w);
    if crowd {
        for (x, z) in [(-5.0, -5.0), (-5.0, 5.0), (5.0, -5.0), (5.0, 5.0)] {
            let pose = Pose::at(DVec3::new(x, 0.1, z));
            w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, pose)).unwrap();
        }
    }
    let top = plate.map_or(0.0, |kg| {
        let size = DVec3::new(1.0, 0.05, 1.0);
        let material =
            Material { density: KilogramsPerCubicMeter::new(kg / (size.x * size.y * size.z)), ..Material::STEEL };
        let under = BodyDesc::dynamic(Shape::cuboid(size), material, Pose::at(DVec3::Y * size.y / 2.0));
        w.add_body(&under).unwrap();
        size.y
    });
    let pose = Pose::new(DVec3::new(0.0, top + 0.25, 0.0), DQuat::from_rotation_z(phase));
    let mut bar = BodyDesc::dynamic(Shape::cuboid(DVec3::new(0.3, 0.1, 0.1)), Material::STEEL, pose);
    bar.velocity = DVec3::Z;
    bar.angular_velocity = DVec3::Z * 100.0;
    w.add_body(&bar).unwrap();
    let start = w.kinetic_energy().value();
    let step = w.settings().step.value();
    let mut t = 0.0;
    while t < 0.175 - step / 2.0 {
        w.step();
        t += step;
    }
    w.kinetic_energy().value() / start
}

/// The mean share kept over the phases.
fn mean_kept(substeps: usize, plate: Option<f64>, crowd: bool) -> f64 {
    let turn = core::f64::consts::PI / f64::from(PHASES);
    (0..PHASES).map(|k| kept(substeps, plate, crowd, f64::from(k) * turn)).sum::<f64>() / f64::from(PHASES)
}

/// The landing at the default settings keeps its energy within 10 % of the reference's, on the ground and on a
/// 100 kg plate (heavier than the 23.6 kg bar) and a 0.5 kg one (lighter). Measured when written: 0.295 against
/// 0.301 on the ground, 0.309 against 0.301 on the heavy plate, 0.506 against 0.470 on the light one; with the step
/// never split, 0.415, 0.419 and 0.531, 13–39 % over. The crowd changes none of the three.
#[test]
fn a_spinning_bar_lands_as_with_sixteen_substeps() {
    for plate in [None, Some(100.0), Some(0.5)] {
        for crowd in [false, true] {
            let (default, reference) = (mean_kept(1, plate, crowd), mean_kept(16, plate, crowd));
            let off = (default - reference).abs() / reference;
            assert!(
                off < 0.1,
                "on {plate:?} kg, crowd {crowd}: kept {default:.3} against {reference:.3} ({off:.3} off)"
            );
        }
    }
}
