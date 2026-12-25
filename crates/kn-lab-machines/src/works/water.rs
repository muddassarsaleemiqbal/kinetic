//! The water main's works: the tank on its stand, the main running down to the valve, the valve's lever as it
//! shuts, the air vessel standing beside it where one is fitted, and a gauge whose needle follows the pressure.

use core::f64::consts::{FRAC_PI_2, PI};

use kn_geom::Shape;
use kn_math::{DQuat, DVec3};
use kn_shell::Placed;
use kn_shell::works::{IRON, RUBBER, STEEL, Spin, Works, rod};
use kn_stress::machines::water::WaterMain;

use super::{BEHIND, Turns};

/// The main as drawn: how long it lies, m, and its bore. The real one runs 200 m, so it is drawn short.
const PIPE: (f64, f64) = (3.6, 0.10);
/// The tank: its size, m, and how high its stand holds it.
const TANK: DVec3 = DVec3::new(0.7, 0.5, 0.7);
const STAND: f64 = 1.3;
/// The valve's body and the lever on it, m.
const VALVE: DVec3 = DVec3::new(0.22, 0.26, 0.22);
const LEVER: f64 = 0.34;
/// The air vessel: its height and radius, m.
const VESSEL: (f64, f64) = (0.6, 0.16);
/// The gauge: its middle over the valve, m, and its radius.
const GAUGE: (f64, f64) = (0.42, 0.13);
/// What the gauge's needle reads at the end of its sweep, Pa, and the sweep itself, rad.
const FULL: f64 = 40.0e5;
const SWEEP: f64 = 1.5 * PI;
/// The water's blue.
const WATER: kn_shell::Paint = kn_shell::Paint { rgb: [86, 132, 170], metal: false };

/// Draws them.
pub(super) fn show(out: &mut Works, main: &WaterMain, turns: &Turns) {
    let r = main.reading();
    let (long, bore) = PIPE;
    let foot = DVec3::new(0.5 * long, 0.5 * bore + 0.1, BEHIND);
    // The main itself, from the tank's stand down to the valve.
    out.put(Shape::cuboid(DVec3::new(long, bore, bore)), IRON, Placed::at(DVec3::new(0.0, foot.y, BEHIND)));
    let head = DVec3::new(-0.5 * long, STAND + 0.5 * TANK.y, BEHIND);
    out.put(Shape::cuboid(TANK), STEEL, Placed::at(head));
    out.put(Shape::cuboid(DVec3::new(bore, STAND, bore)), IRON, Placed::at(head - DVec3::Y * 0.5 * (STAND + TANK.y)));
    // The valve, its lever on top of it along the main while it is open, turned a quarter towards the eye as it shuts.
    out.put(Shape::cuboid(VALVE), STEEL, Placed::at(foot));
    let hinge = Placed::at(foot + DVec3::Y * (0.5 * VALVE.y + 0.02)).turned(DQuat::from_rotation_z(FRAC_PI_2));
    out.blade((0.0, LEVER, 0.04), RUBBER, &hinge, Spin { angle: FRAC_PI_2 * (1.0 - r.line.open), rate: 0.0 });
    // The gauge over it: its face, and a needle that sweeps with the pressure.
    let face = foot + DVec3::new(0.0, GAUGE.0, 0.5 * VALVE.z + 0.06);
    let plate = Placed::at(face).turned(DQuat::from_rotation_y(FRAC_PI_2));
    out.put(rod(0.03, GAUGE.1), STEEL, plate);
    let round = SWEEP * (r.line.pressure / FULL).clamp(0.0, 1.0) - 0.75 * PI;
    // Before its face, or the plate would hide it.
    let before = Placed::at(face + DVec3::Z * 0.022).turned(plate.rotation);
    out.blade((0.0, 0.9 * GAUGE.1, 0.02), RUBBER, &before, Spin { angle: round, rate: 0.0 });
    // The air vessel, where one is on the line.
    if r.vessel {
        let (high, wide) = VESSEL;
        let at = foot + DVec3::new(-0.45, 0.5 * high, 0.0);
        out.shaft((high, wide), STEEL, &Placed::at(at).turned(DQuat::from_rotation_z(FRAC_PI_2)), turns.of(1));
    }
    // What a burst main throws out.
    if r.line.burst {
        let jet = foot + DVec3::new(-0.35, 0.35, 0.0);
        out.put(Shape::cuboid(DVec3::new(0.22, 0.7, 0.10)), WATER, Placed::at(jet));
    }
}
