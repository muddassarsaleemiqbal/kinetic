//! The gas turbine's works, twice their size and cut open: its starter on its gears, the compressor and the turbine that drives it on one shaft, the burner round that, the power
//! turbine on a shaft of its own, the pair of gears to the output, its coupling, its flywheel and its brake.

use kn_shell::draw::f32_of;

use super::*;

/// The flame's paint, and the turbine blades'.
const FLAME: Paint = Paint { rgb: [250, 150, 48], metal: false };
const NIMONIC: Paint = Paint { rgb: [150, 140, 128], metal: true };
/// The output's pinion and its wheel, m; the starter's.
const REDUCES: (f64, f64) = (0.06, 0.35);
const CRANKS: (f64, f64) = (0.05, 0.215);

/// A shaft from `from` to `to` along the row, `up` over the ground.
fn along(out: &mut Works, (from, to): (f64, f64), up: f64, radius: f64, spin: Spin) {
    out.shaft((to - from, radius), STEEL, &Placed::at(DVec3::new(0.5 * (from + to), up, BEHIND)), spin);
}

pub(super) fn turbine(out: &mut Works, s: &TestStand) {
    let [starter, gas, power, gear, wheel] = s.shafts().map(|(angle, rate)| Spin { angle, rate });
    let on = |x: f64, up: f64| Placed::at(DVec3::new(x, up, BEHIND));
    // Its starter, geared down from the gas generator.
    let low = LIES - CRANKS.0 - CRANKS.1;
    out.electric(&on(-1.62, low), 0.6, starter);
    out.shaft((0.05, CRANKS.1), IRON, &on(-1.98, low), starter);
    out.shaft((0.07, CRANKS.0), STEEL, &on(-1.98, LIES), gas);
    // The gas generator: six wheels that squeeze the air along its shaft, one that flings it out, and the two that drive them.
    along(out, (-2.05, 0.62), LIES, 0.035, gas);
    for k in 0..6 {
        let on_way = f64::from(k) / 5.0;
        out.bladed(
            &on(-1.6 + 0.12 * f64::from(k), LIES),
            (0.13 + 0.05 * on_way, 0.3 - 0.03 * on_way, 0.05),
            13,
            STEEL,
            gas,
        );
    }
    out.bladed(&on(-0.8, LIES), (0.12, 0.31, 0.11), 11, STEEL, gas);
    out.half_case(&on(-1.25, LIES), (0.86, 0.33), VEIL);
    // The burner round the shaft, its flame as large as the gas is hot.
    out.half_case(&on(-0.2, LIES), (0.9, 0.36), IRON);
    let gone = 0.01;
    let burns = if s.engine().lit() { ((s.reading().gas[0] - 200.0) / 900.0).clamp(0.2, 1.4) } else { gone };
    for k in 0..5 {
        let turn = DQuat::from_rotation_x(-core::f64::consts::PI * (0.1 + 0.2 * f64::from(k)));
        let at = DVec3::new(-0.25, LIES, BEHIND) + turn * (DVec3::Y * 0.2);
        let tongue = Shape::Capsule { half_length: Meters::new(0.2), radius: Meters::new(0.045) };
        let size = f32_of(burns);
        out.put(tongue, FLAME, Placed::at(at).turned(turn).scaled([size, size, size].into()));
    }
    for x in [0.42, 0.56] {
        out.bladed(&on(x, LIES), (0.16, 0.28, 0.05), 17, NIMONIC, gas);
    }
    // The power turbine, which nothing but the gas joins to them; burst, its wheels are gone.
    let tips = if s.stage() == Stage::Burst { 0.17 } else { 0.31 };
    for x in [0.8, 0.95] {
        out.bladed(&on(x, LIES), (0.15, tips, 0.055), 15, NIMONIC, power);
    }
    out.half_case(&on(0.68, LIES), (0.76, 0.34), VEIL);
    along(out, (0.72, 1.32), LIES, 0.035, power);
    output(out, s, (power, gear, wheel));
}

/// The gears behind the power turbine and what they drive.
fn output(out: &mut Works, s: &TestStand, (power, gear, wheel): (Spin, Spin, Spin)) {
    let on = |x: f64, up: f64| Placed::at(DVec3::new(x, up, BEHIND));
    let low = LIES - REDUCES.0 - REDUCES.1;
    out.shaft((0.09, REDUCES.0), STEEL, &on(1.25, LIES), power);
    out.shaft((0.07, REDUCES.1), IRON, &on(1.25, low), gear);
    along(out, (1.15, 1.5), low, 0.05, gear);
    // Its coupling's two flanges, apart once it has sheared.
    let gap = if s.parted() { 0.09 } else { 0.045 };
    out.shaft((0.04, 0.12), STEEL, &on(1.5, low), gear);
    out.shaft((0.04, 0.12), STEEL, &on(1.5 + gap, low), wheel);
    along(out, (1.62, 2.6), low, 0.05, wheel);
    out.shaft((0.12, 0.36), IRON, &on(1.85, low), wheel);
    // The brake: its rotor's vanes in the water, and the half of its housing that holds them back.
    out.bladed(&on(2.3, low), (0.1, 0.24, 0.1), 9, STEEL, wheel);
    out.half_case(&on(2.3, low), (0.3, 0.27), VEIL);
    leg(out, -0.62);
    leg(out, 1.08);
}
