//! What gives power and turns nothing: bench 5's pack of cells with the pump that cools it, its starting battery in its bath, and bench 2's switchyard with its
//! breakers, its transformer, its bank and an arc on its board. A bar is as long as what it stands for: charge green, heat red.

use bevy::prelude::Vec3;
use kn_geom::Shape;
use kn_math::{DQuat, DVec3};
use kn_shell::draw::f32_of;
use kn_shell::works::{IRON, STEEL, Spin, VEIL, Works, rod};
use kn_shell::{Paint, Placed};
use kn_stress::machines::cells::{CellLab, SUSPECT};
use kn_stress::machines::crank::CrankRig;
use kn_stress::machines::yard::Yard;

use super::BEHIND;

const fn matt(rgb: [u8; 3]) -> Paint {
    Paint { rgb, metal: false }
}

const CHARGE: Paint = matt([70, 168, 84]);
const HEAT: Paint = matt([214, 60, 36]);
const CASE: Paint = matt([52, 60, 72]);
const COOL: Paint = matt([70, 130, 180]);
const BOARD: Paint = matt([204, 206, 200]);
const TANK: Paint = matt([108, 128, 118]);
const COPPER: Paint = Paint { rgb: [184, 112, 62], metal: true };
const GLAZE: Paint = matt([140, 74, 48]);
const ARC: Paint = matt([250, 246, 255]);
/// A cell: along the row, up and across, m; how many stand in a row, and how far apart the cells and the rows are.
const CELL: [f64; 3] = [0.1, 0.17, 0.07];
const ROW: usize = 24;
const APART: [f64; 2] = [0.112, 0.34];
/// How warm a cell stands with no bar on it and with a whole one, °C, and how long that is, m.
const WARM: [f64; 2] = [25.0, 300.0];
const TALL: f64 = 0.35;
/// The coolant pump's speed, rad/s: 2,400 rpm, a car's (its flow is all that the pack has of it).
const PUMP: f64 = 251.0;
/// The bank's steps.
const STEPS: usize = 6;

fn count(k: usize) -> f64 {
    u32::try_from(k).map_or(0.0, f64::from)
}

/// `there` as a scale: whole, or too small to see.
fn whole(there: bool) -> Vec3 {
    if there { Vec3::ONE } else { Vec3::splat(1e-3) }
}

/// A bar `size` whose foot is at `foot`, `share` of its height up.
fn bar(out: &mut Works, size: [f64; 3], foot: DVec3, share: f64, paint: Paint) {
    let share = share.clamp(1e-3, 1.0);
    let at = Placed::at(foot + DVec3::Y * (0.5 * share * size[1])).scaled(Vec3::new(1.0, f32_of(share), 1.0));
    out.put(Shape::cuboid(DVec3::from_array(size)), paint, at);
}

fn block(out: &mut Works, size: [f64; 3], at: DVec3, paint: Paint) {
    out.put(Shape::cuboid(DVec3::from_array(size)), paint, Placed::at(at));
}

/// The pack, row behind row on its cold plate, each cell with its charge before it and its heat over it; the barriers and the nail where they are; and the pump.
pub(super) fn cells(out: &mut Works, lab: &CellLab) {
    let (pack, setup) = (lab.pack(), lab.setup());
    let [wide, tall, deep] = CELL;
    let rows = pack.cells().len().div_ceil(ROW);
    let place = |k: usize| {
        let (row, along) = (k / ROW, k % ROW);
        let x = APART[0] * (count(along) - 0.5 * (count(ROW) - 1.0));
        DVec3::new(x, 0.3 + 0.12 * count(row), BEHIND + 0.5 - APART[1] * count(row))
    };
    let long = APART[0] * count(ROW) + 0.1;
    for row in 0..rows {
        let under = place(row * ROW);
        block(out, [long, 0.03, 0.16], DVec3::new(0.0, under.y - 0.014, under.z), STEEL);
        block(
            out,
            [long - 0.06, 0.012 + 0.12 * count(row) + 0.24, 0.05],
            DVec3::new(0.0, 0.5 * under.y - 0.03, under.z),
            VEIL,
        );
    }
    for (k, (cell, temperature)) in pack.cells().iter().zip(pack.temperatures()).enumerate() {
        let foot = place(k);
        block(out, CELL, foot + DVec3::Y * (0.5 * tall), CASE);
        let face = foot + DVec3::new(0.0, 0.01, 0.5 * deep);
        bar(out, [0.7 * wide, 0.9 * tall, 0.012], face, cell.state_of_charge(), CHARGE);
        let [none, all] = WARM;
        let hot = (temperature - 273.15 - none) / (all - none);
        bar(out, [0.6 * wide, TALL, 0.6 * deep], foot + DVec3::Y * (tall - 0.004), hot, HEAT);
        let beside = Placed::at(foot + DVec3::new(0.5 * APART[0], 0.55 * tall, 0.0));
        out.put(Shape::cuboid(DVec3::new(0.007, 1.25 * tall, 1.3 * deep)), BOARD, beside.scaled(whole(setup.barrier)));
    }
    let nail = place(SUSPECT) + DVec3::new(0.0, tall + 0.05, 0.02);
    let up = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
    out.put(rod(0.22, 0.008), STEEL, Placed::at(nail).turned(up).scaled(whole(setup.nailed)));
    // Its pump: a motor, its impeller in an open housing, and the pipe to the plates.
    let rate = if setup.pump { PUMP } else { 0.0 };
    let spin = Spin { angle: rate * lab.reading().time, rate };
    let hub = DVec3::new(0.5 * long + 0.45, 0.36, BEHIND + 0.5);
    out.electric(&Placed::at(hub + DVec3::X * 0.28), 0.6, spin);
    out.bladed(&Placed::at(hub), (0.03, 0.11, 0.05), 6, COPPER, spin);
    out.put(rod(0.02, 0.135), IRON, Placed::at(hub - DVec3::X * 0.05));
    out.put(rod(0.36, 0.022), COOL, Placed::at(hub - DVec3::new(0.235, 0.085, 0.0)));
    block(out, [0.7, 0.05, 0.3], DVec3::new(hub.x + 0.14, 0.18, hub.z), VEIL);
}

/// The starting battery in its bath: six caps, two posts and their leads, what charge it has on its side and how high its water stands.
pub(super) fn battery(out: &mut Works, rig: &CrankRig) {
    let middle = DVec3::new(0.0, 0.0, BEHIND + 0.5);
    let at = |x: f64, y: f64, z: f64| middle + DVec3::new(x, y, z);
    for (size, x, z) in [
        ([1.5, 0.3, 0.03], 0.0, 0.42),
        ([1.5, 0.3, 0.03], 0.0, -0.42),
        ([0.03, 0.29, 0.86], -0.735, 0.0),
        ([0.03, 0.29, 0.86], 0.735, 0.0),
    ] {
        block(out, size, at(x, 0.36, z), STEEL);
    }
    // Clear of the bath's walls on every side, so that no face of the liquid lies in one of theirs.
    block(out, [1.42, 0.2, 0.78], at(0.0, 0.31, 0.0), COOL);
    block(out, [1.44, 0.2, 0.8], at(0.0, 0.1, 0.0), VEIL);
    block(out, [0.96, 0.62, 0.5], at(0.0, 0.62, 0.0), CASE);
    block(out, [0.98, 0.05, 0.52], at(0.0, 0.94, 0.0), VEIL);
    for k in 0..6 {
        let x = 0.15 * (count(k) - 2.5);
        out.put(
            rod(0.03, 0.045),
            BOARD,
            Placed::at(at(x, 0.975, 0.0)).turned(DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2)),
        );
    }
    for (x, paint) in [(-0.38, matt([30, 30, 34])), (0.38, matt([196, 40, 32]))] {
        out.put(
            rod(0.12, 0.04),
            STEEL,
            Placed::at(at(x, 1.0, 0.14)).turned(DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2)),
        );
        let ends = [at(x, 1.04, 0.14), at(1.9 * x, 1.2, 0.0), at(2.6 * x, 0.9, -0.3), at(2.9 * x, 0.02, -0.5)];
        for pair in ends.windows(2) {
            let &[from, to] = pair else { continue };
            let turn = DQuat::from_rotation_arc(DVec3::X, (to - from).normalize_or(DVec3::X));
            out.put(rod((to - from).length() + 0.02, 0.022), paint, Placed::at(0.5 * (from + to)).turned(turn));
        }
    }
    let (charge, _) = rig.state();
    bar(out, [0.1, 0.44, 0.02], at(-0.3, 0.45, 0.255), charge, CHARGE);
    bar(out, [0.1, 0.44, 0.02], at(-0.12, 0.45, 0.255), rig.condition().water, COOL);
}

/// A three-pole breaker at `x`: its cubicle, its fixed contacts and its blades, which swing out when it opens.
fn breaker(out: &mut Works, x: f64, closed: bool) {
    let z = BEHIND + 0.4;
    block(out, [0.62, 1.2, 0.3], DVec3::new(x, 0.6, z - 0.2), BOARD);
    let lean = if closed { 0.0 } else { 0.9 };
    for k in 0..3 {
        let on = x + 0.18 * (count(k) - 1.0);
        block(out, [0.05, 0.08, 0.1], DVec3::new(on, 0.98, z), COPPER);
        block(out, [0.05, 0.08, 0.1], DVec3::new(on, 0.46, z), COPPER);
        let turn = DQuat::from_rotation_x(lean);
        let hinge = DVec3::new(on, 0.46, z + 0.07);
        out.put(
            Shape::cuboid(DVec3::new(0.03, 0.56, 0.025)),
            STEEL,
            Placed::at(hinge + turn * (DVec3::Y * 0.27)).turned(turn),
        );
    }
    // The bar that ties its blades.
    let turn = DQuat::from_rotation_x(lean);
    let at = DVec3::new(x, 0.46, z + 0.07) + turn * DVec3::new(0.0, 0.3, 0.025);
    out.put(Shape::cuboid(DVec3::new(0.46, 0.04, 0.03)), GLAZE, Placed::at(at).turned(turn));
}

/// The yard: its breaker, the transformer, the board's breaker, the bank's cans with those that are in lit, and the arc where the spanner fell.
pub(super) fn yard(out: &mut Works, y: &Yard) {
    let r = y.reading();
    let [feeds, board] = r.closed;
    breaker(out, -1.75, feeds);
    breaker(out, 0.75, board);
    let z = BEHIND + 0.2;
    // The transformer: its tank with its fins, its bushings and its oil's conservator.
    let tank = DVec3::new(-0.55, 0.0, z);
    block(out, [0.9, 0.85, 0.5], tank + DVec3::Y * 0.5, TANK);
    for k in 0..8 {
        let x = 0.1 * (count(k) - 3.5);
        block(out, [0.02, 0.62, 0.14], tank + DVec3::new(x, 0.5, 0.31), TANK);
    }
    for k in 0..3 {
        let foot = tank + DVec3::new(0.24 * (count(k) - 1.0), 0.92, 0.0);
        let up = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
        out.put(rod(0.34, 0.035), GLAZE, Placed::at(foot + DVec3::Y * 0.15).turned(up));
        for ring in 0..3 {
            out.put(rod(0.02, 0.06), GLAZE, Placed::at(foot + DVec3::Y * (0.06 + 0.08 * count(ring))).turned(up));
        }
        out.put(rod(0.08, 0.015), COPPER, Placed::at(foot + DVec3::Y * 0.35).turned(up));
    }
    out.put(rod(0.7, 0.1), TANK, Placed::at(tank + DVec3::new(0.0, 1.45, -0.2)));
    for x in [-0.25, 0.25] {
        block(out, [0.05, 0.62, 0.05], tank + DVec3::new(x, 1.14, -0.2), TANK);
    }
    // The bank: a can for each step, a green lamp on those that are in and a red one on those lost.
    let (on, lost) = r.bank;
    for k in 0..STEPS {
        let foot = DVec3::new(1.4 + 0.2 * count(k), 0.0, z);
        let up = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
        out.put(rod(0.5, 0.08), STEEL, Placed::at(foot + DVec3::Y * 0.3).turned(up));
        out.put(rod(0.08, 0.02), GLAZE, Placed::at(foot + DVec3::Y * 0.58).turned(up));
        let lamp = Placed::at(foot + DVec3::new(0.0, 0.42, 0.08));
        let gone = k + lost >= STEPS;
        let cube = Shape::cuboid(DVec3::splat(0.05));
        out.put(cube, CHARGE, lamp.scaled(whole(k < on && !gone)));
        out.put(cube, HEAT, lamp.scaled(whole(gone)));
    }
    // The arc on the board, as wide as it is strong, m for some kiloamperes.
    let (burns, amps, ..) = r.arc;
    let wide = if burns { (0.04 * amps).clamp(0.15, 0.6) } else { 1e-3 };
    let at = Placed::at(DVec3::new(0.75, 0.72, BEHIND + 0.6)).scaled(Vec3::splat(f32_of(wide)));
    out.put(Shape::Sphere { radius: kn_units::Meters::new(0.5) }, ARC, at);
}
