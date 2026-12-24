//! The testing machine's rams and what they work on, as its gauge reads them (`PLAN.md` §14.2): a tube bent at its root, a column that bows, a lap joint that
//! slips and shears its bolt off, a weld that tears; and the motors that turn its winches' drums.

use core::f64::consts::{FRAC_PI_2, PI};

use kn_geom::Shape;
use kn_math::{DQuat, DVec3};
use kn_shell::draw::f32_of;
use kn_shell::works::{Bit, IRON, STEEL, Spin, VEIL, Works, across, rod};
use kn_shell::{Paint, Placed};
use kn_stress::damage::{Gauge, Station, TestingMachine};
use kn_structure::Bolted;

/// The underside of the machine's crosshead, the top of its bed and the inner face of its posts, m.
const HEAD: f64 = 2.9;
const BED: f64 = 0.3;
const POST: f64 = 1.1;
/// The bent tube: where it is held, how long and how wide it is, m; and the pieces a specimen that bends is drawn in.
const ROOT: DVec3 = DVec3::new(-0.6, 1.5, 0.0);
const TUBE: [f64; 2] = [1.0, 0.1];
const PIECES: u32 = 12;
/// The column's length and diameter, m.
const COLUMN: [f64; 2] = [2.0, 0.0603];
/// The lap joint's and the weld's plates: long, thick and wide, m; how high they lie, and the bolt.
const PLATE: [f64; 3] = [0.3, 0.02, 0.1];
const HIGH: f64 = 1.5;
const M12: f64 = 0.012;
/// How far a joint slides when friction lets go, until the bolt bears, and how far apart one is drawn that has parted, m.
const SLIP: f64 = 0.001;
const APART: f64 = 0.05;
/// How the winches' motors are geared to their drums: a whole number, so that a drum's angle that starts again leaves theirs.
const GEARED: f64 = 40.0;

/// The specimen's paint, brighter than the machine's.
const SPECIMEN: Paint = Paint { rgb: [186, 190, 196], metal: true };

/// Which works these are, for a piece keeps its shape.
pub(super) const fn which(machine: &TestingMachine) -> u8 {
    match machine.station {
        Station::Bend => 200,
        Station::Press => 201,
        Station::Bolt => 202,
        Station::Weld => 203,
        Station::Wound => 204,
        Station::Tip => 205,
        Station::Alloy => 206,
        Station::Door => 207,
        Station::Sections => 208,
        Station::Unheld => 209,
        Station::Lashed => 210,
        Station::Rigged => 211,
        Station::Parting => 212,
        Station::Snapping => 213,
        Station::Skin => 214,
        // Their weights, their wrenches and their lifting ram are the stations' own.
        Station::Jib | Station::Giving | Station::Seizing => 0,
    }
}

/// The machine's rams, specimen and motors now.
pub(super) fn bits(machine: &TestingMachine, speed: f64) -> Vec<Bit> {
    let mut out = Works::new(speed);
    match machine.gauge() {
        Gauge::Bend { tip, plastic, released, .. } => bend(&mut out, (tip, plastic), released),
        Gauge::Press { bow, .. } => press(&mut out, bow.unwrap_or(0.0)),
        Gauge::Bolt { state, .. } => bolt(&mut out, state),
        Gauge::Weld { utilisation, .. } => weld(&mut out, utilisation >= 1.0),
        Gauge::Wound(_) => winches(&mut out, machine),
        _ => super::presses::show(&mut out, machine),
    }
    out.bits
}

/// A bar `wide` along `points`, each piece running into the next.
fn bar(out: &mut Works, points: &[DVec3], wide: f64, round: bool) {
    for (k, pair) in points.windows(2).enumerate() {
        let &[a, b] = pair else { continue };
        let along = b - a;
        // Every second one a hair thinner, so that no two lie in one plane where they meet.
        let wide = if k % 2 == 0 { wide } else { wide - 0.002 };
        // A piece keeps its shape and is stretched as it bends.
        let long = f32_of(along.length() + 0.012);
        let shape = if round { rod(1.0, 0.5 * wide) } else { Shape::cuboid(DVec3::new(1.0, wide, wide)) };
        let turn = DQuat::from_rotation_arc(DVec3::X, along.normalize_or(DVec3::X));
        out.put(shape, SPECIMEN, Placed::at(0.5 * (a + b)).turned(turn).scaled([long, 1.0, 1.0].into()));
    }
}

/// The points of a specimen, `at` giving that at each share of its length.
fn points(at: impl Fn(f64) -> DVec3) -> Vec<DVec3> {
    (0..=PIECES).map(|k| at(f64::from(k) / f64::from(PIECES))).collect()
}

/// The cantilever, its root in a block on the machine's post and its tip under the ram.
fn bend(out: &mut Works, (tip, plastic): (f64, f64), released: bool) {
    let [long, wide] = TUBE;
    // What it has turned at its root for good, and over that the cantilever's own curve, `(3 s² − s³) / 2` of its tip's travel.
    let set = plastic * long;
    let curve = |s: f64| {
        let down = set * s + (tip - set) * 0.5 * s * s * (3.0 - s);
        ROOT + DVec3::new(long * s, -down, 0.0)
    };
    bar(out, &points(curve), wide, false);
    out.put(Shape::cuboid(DVec3::new(0.56, 0.3, 0.3)), IRON, Placed::at(ROOT - DVec3::X * 0.24));
    let end = curve(1.0) + DVec3::new(-0.05, 0.5 * wide, 0.0);
    // Let go, the ram has gone back up.
    let eye = if released { DVec3::new(end.x, ROOT.y + 0.25, 0.0) } else { end + DVec3::Y * 0.04 };
    down(out, eye, 0.7);
}

/// A ram from the crosshead down to `eye`, its barrel `closed` long, with a shoe on its end.
fn down(out: &mut Works, eye: DVec3, closed: f64) {
    out.ram([eye.with_y(HEAD + 0.02), eye], (0.16, 0.08), closed);
    out.put(rod(0.05, 0.07), STEEL, Placed::at(eye).turned(DQuat::from_rotation_z(FRAC_PI_2)));
}

/// The column on its pins, its middle `bow` out of line.
fn press(out: &mut Works, bow: f64) {
    let [long, wide] = COLUMN;
    // A sine of that height is shorter over its ends by `π² b² / 4 L`.
    let tall = long - PI * PI * bow * bow / (4.0 * long);
    let foot = DVec3::Y * (BED + 0.02);
    bar(out, &points(|s| foot + DVec3::new(bow * kn_math::det::sin(PI * s), tall * s, 0.0)), wide, true);
    out.put(rod(0.2, 0.05), IRON, Placed::at(foot).turned(across()));
    let top = foot + DVec3::Y * tall;
    out.put(rod(0.2, 0.05), IRON, Placed::at(top).turned(across()));
    down(out, top + DVec3::Y * 0.06, 0.3);
}

/// The grips on two plates that are pulled apart, the right one's `off` further out: a bar to the left post, and a ram to the right.
fn grips(out: &mut Works, off: f64, [left, right]: [f64; 2]) {
    let [long, thick, wide] = PLATE;
    let end = long - 0.06;
    for (x, y) in [(-end, left), (end + off, right)] {
        for up in [-1.0, 1.0] {
            let jaw = DVec3::new(x + 0.06 * x.signum(), y + up * (0.5 * thick + 0.025), 0.0);
            out.put(Shape::cuboid(DVec3::new(0.14, 0.055, wide + 0.04)), IRON, Placed::at(jaw));
        }
        out.put(
            Shape::cuboid(DVec3::new(0.08, 0.13, 0.12)),
            VEIL,
            Placed::at(DVec3::new(x + 0.15 * x.signum(), y, 0.0)),
        );
    }
    let at = DVec3::new(-0.5 * (POST + end + 0.15), left, 0.0);
    out.put(rod(POST - end - 0.13, 0.03), STEEL, Placed::at(at));
    out.ram([DVec3::new(POST + 0.02, right, 0.0), DVec3::new(end + off + 0.15, right, 0.0)], (0.12, 0.06), 0.5);
}

/// A plate from `from` along x, its middle at the height `y`.
fn plate(out: &mut Works, from: f64, y: f64) {
    let [long, thick, wide] = PLATE;
    out.put(Shape::cuboid(DVec3::new(long, thick, wide)), SPECIMEN, Placed::at(DVec3::new(from + 0.5 * long, y, 0.0)));
}

/// The lap joint: a plate on a plate with a bolt through both, slipped until it bears, or sheared off between them.
fn bolt(out: &mut Works, state: Bolted) {
    let off = match state {
        Bolted::Held => 0.0,
        Bolted::Slipped => SLIP,
        Bolted::Broken => APART,
    };
    let [long, thick, _] = PLATE;
    // A hair between them, so that their faces are no one plane.
    let [low, high] = [HIGH - 0.5 * thick - 0.0004, HIGH + 0.5 * thick + 0.0004];
    plate(out, 0.05 - long, low);
    plate(out, -0.05 + off, high);
    grips(out, off, [low, high]);
    let upright = DQuat::from_rotation_z(FRAC_PI_2);
    let mut round = |x: f64, y: f64, (tall, wide): (f64, f64)| {
        out.put(rod(tall, 0.5 * wide), STEEL, Placed::at(DVec3::new(x, y, 0.0)).turned(upright));
    };
    // Its nut and the shank in the lower plate stay with that; its head goes with the upper.
    round(0.0, low - 0.5 * thick - 0.005, (0.0104, 0.019));
    round(0.0, low - 0.006, (thick + 0.02, M12));
    round(off, high + 0.5 * thick + 0.0035, (0.0075, 0.0185));
    round(off, high + 0.001, (thick, M12 - 0.0006));
}

/// The fillet weld: a plate on a plate, the upper's end welded to the lower along its edge, or torn off it.
fn weld(out: &mut Works, torn: bool) {
    let off = if torn { APART } else { 0.0 };
    let [long, thick, wide] = PLATE;
    let [low, high] = [HIGH - 0.5 * thick - 0.0004, HIGH + 0.5 * thick + 0.0004];
    plate(out, 0.05 - long, low);
    plate(out, -0.05 + off, high);
    grips(out, off, [low, high]);
    // A 4 mm throat is a bead of 5.7 mm legs; it tears through that and stays on the lower plate.
    let bead = Paint { rgb: [120, 104, 92], metal: true };
    let at = DVec3::new(-0.05, HIGH + 0.001, 0.0);
    let turn = DQuat::from_rotation_z(0.25 * PI);
    out.put(Shape::cuboid(DVec3::new(0.008, 0.008, wide - 0.004)), bead, Placed::at(at).turned(turn));
}

/// The winches' motors, geared to their drums, on the beam they hang from.
fn winches(out: &mut Works, machine: &TestingMachine) {
    let drums = machine.drums();
    for (at, [angle, rate]) in &drums {
        let spin = Spin { angle: *angle, rate: *rate };
        let motor = *at;
        let along = |z: f64| Placed::at(motor + DVec3::Z * z).turned(across());
        out.shaft((0.5, 0.03), STEEL, &along(0.25), spin);
        out.put(Shape::cuboid(DVec3::new(0.26, 0.3, 0.16)), VEIL, Placed::at(motor + DVec3::Z * 0.36));
        out.electric(&along(0.66), 0.44, spin.geared(GEARED));
    }
    // A gantry over both.
    let (reach, top) = (2.1, 5.45);
    out.put(Shape::cuboid(DVec3::new(0.18, 0.16, 2.0 * reach)), IRON, Placed::at(DVec3::Y * top));
    for z in [-reach + 0.1, reach - 0.1] {
        out.put(Shape::cuboid(DVec3::new(0.14, top, 0.14)), IRON, Placed::at(DVec3::new(0.0, 0.5 * top - 0.01, z)));
    }
    for (at, _) in drums {
        for z in [-0.12, 0.44] {
            let from = at.with_z(at.z + z);
            let tall = top - from.y;
            out.put(Shape::cuboid(DVec3::new(0.05, tall, 0.04)), IRON, Placed::at(from + DVec3::Y * (0.5 * tall)));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every station's works keep their pieces and those their shapes from start to end, and something of each moves as it is worked.
    #[test]
    fn each_specimen_gives_as_it_is_worked() {
        for station in [Station::Bend, Station::Press, Station::Bolt, Station::Weld, Station::Wound] {
            let mut machine = TestingMachine::new(station);
            let first = bits(&machine, 1.0);
            let mut moved = 0.0_f64;
            for _ in 0..(40 * 60) {
                machine.frame();
                let now = bits(&machine, 1.0);
                assert_eq!(now.len(), first.len(), "{station:?}");
                assert!(now.iter().zip(&first).all(|(a, b)| a.shape == b.shape), "{station:?}");
                let turned = |a: &Bit, b: &Bit| a.at.rotation.angle_between(b.at.rotation);
                let far = |a: &Bit, b: &Bit| a.at.position.distance(b.at.position) + turned(a, b);
                moved = now.iter().zip(&first).map(|(a, b)| far(a, b)).fold(moved, f64::max);
            }
            assert!(moved > 0.04, "{station:?} moved {moved}");
        }
    }
}
