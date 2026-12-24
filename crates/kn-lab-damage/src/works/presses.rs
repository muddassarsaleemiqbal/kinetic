//! The rams of the testing machine's other stations and what holds them (`PLAN.md` §14.2): gantries over the beams that are pushed down, posts beside what
//! is pulled, a lorry's ram under the deck that tips, and the air gun whose balls strike the door's skin. Where a ram's eye is the station says.

use kn_geom::Shape;
use kn_math::{DQuat, DVec3};
use kn_shell::works::{IRON, STEEL, VEIL, Works, rod};
use kn_shell::{Paint, Placed};
use kn_stress::damage::{SHUT, Station, TestingMachine};

/// A ram's bore and its rod, m, and how long its barrel is.
const RAM: (f64, f64) = (0.10, 0.05);
const BARREL: f64 = SHUT - 0.05;
/// The deck's ram: its tubes' widths, the outermost first, how long each is, m, and how far each comes out.
const TUBES: [f64; 5] = [0.20, 0.17, 0.14, 0.11, 0.08];
const EACH: [f64; 2] = [0.40, 0.44];
/// The door skin's frame: its half breadth and length to its legs, and the height of its underside, m.
const FRAME: [f64; 3] = [0.54, 0.44, 0.8];
/// How high the air gun's muzzle stands, how long its barrel is and how wide, m.
const MUZZLE: f64 = 1.39;
const GUN: [f64; 2] = [0.75, 0.07];

/// The station's rams and what they stand on or hang from.
pub(super) fn show(out: &mut Works, machine: &TestingMachine) {
    let rams = machine.rams();
    match machine.station {
        Station::Tip => {
            overhead(out, &rams);
            // The rail that the held beam's braces are bolted to, on its posts.
            out.put(Shape::cuboid(DVec3::new(5.6, 0.14, 0.09)), IRON, Placed::at(DVec3::new(0.0, 1.6, -1.42)));
            for x in [-2.5, 2.5] {
                out.put(Shape::cuboid(DVec3::new(0.12, 1.55, 0.07)), VEIL, Placed::at(DVec3::new(x, 0.77, -1.42)));
            }
        }
        Station::Alloy | Station::Sections | Station::Unheld => overhead(out, &rams),
        Station::Snapping => {
            // The arms' three, and the two on the posts behind.
            let (arms, posts) = rams.split_at_checked(3).unwrap_or((&rams, &[]));
            overhead(out, arms);
            overhead(out, posts);
        }
        Station::Rigged => {
            beside(out, &rams);
            // The beam it all hangs from, on its legs.
            for z in [-2.8, 2.8] {
                out.put(Shape::cuboid(DVec3::new(0.14, 2.32, 0.14)), VEIL, Placed::at(DVec3::new(0.0, 1.155, z)));
            }
        }
        Station::Parting => beside(out, &rams),
        Station::Door => {
            beside(out, &rams);
            // What the frame's sill stands on.
            for x in [-0.5, 1.3] {
                out.put(Shape::cuboid(DVec3::new(0.14, 0.38, 0.3)), VEIL, Placed::at(DVec3::new(x, 0.18, 0.0)));
            }
        }
        Station::Lashed => {
            rams.iter().for_each(|r| under(out, *r));
            // The trestle that the deck is hinged on.
            out.put(Shape::cuboid(DVec3::new(0.16, 0.5, 5.3)), VEIL, Placed::at(DVec3::new(-1.42, 0.245, 0.0)));
        }
        Station::Skin => gun(out),
        _ => {}
    }
}

/// Rams that hang from one gantry across z.
fn overhead(out: &mut Works, rams: &[[DVec3; 2]]) {
    let (Some([first, _]), Some([last, _])) = (rams.first(), rams.last()) else { return };
    for &[foot, eye] in rams {
        out.ram([foot, eye], RAM, BARREL);
    }
    let (from, to) = (first.z.min(last.z) - 0.45, first.z.max(last.z) + 0.45);
    let top = first.y + 0.07;
    let at = first.with_y(top).with_z(0.5 * (from + to));
    out.put(Shape::cuboid(DVec3::new(0.18, 0.16, to - from)), IRON, Placed::at(at));
    for z in [from + 0.08, to - 0.08] {
        let leg = Shape::cuboid(DVec3::new(0.13, top, 0.13));
        out.put(leg, VEIL, Placed::at(first.with_y(0.5 * top - 0.005).with_z(z)));
    }
}

/// Rams that pull, each from a post, or from a plate on the floor where it pulls straight down.
fn beside(out: &mut Works, rams: &[[DVec3; 2]]) {
    for &[foot, eye] in rams {
        out.ram([foot, eye], RAM, BARREL);
        let tall = foot.y + 0.1;
        let away = (foot - eye).with_y(0.0).normalize_or_zero();
        let (size, off) =
            if tall > 0.2 { (DVec3::new(0.22, tall, 0.22), 0.09) } else { (DVec3::new(0.3, 0.06, 0.3), 0.0) };
        let turn = DQuat::from_rotation_arc(DVec3::X, if off > 0.0 { away } else { DVec3::X });
        let at = (foot + away * off).with_y(0.5 * size.y - 0.004);
        out.put(Shape::cuboid(size), VEIL, Placed::at(at).turned(turn));
    }
}

/// The deck's ram, tube in tube, the widest out first as the oil sends them.
fn under(out: &mut Works, [foot, eye]: [DVec3; 2]) {
    let way = (eye - foot).normalize_or(DVec3::Y);
    let turn = DQuat::from_rotation_arc(DVec3::X, way);
    let [each, long] = EACH;
    let mut left = (eye - foot).length() - long;
    let mut end = long;
    for (k, wide) in (0_u8..).zip(TUBES) {
        if k > 0 {
            let more = left.clamp(0.0, each);
            left -= more;
            end += more;
        }
        // Each a little shorter than the one round it, so that no two ends lie in one plane.
        let own = long - 0.012 * f64::from(k);
        let paint = if k == 0 { IRON } else { STEEL };
        out.put(rod(own, 0.5 * wide), paint, Placed::at(foot + way * (end - 0.5 * own)).turned(turn));
    }
    out.put(Shape::cuboid(DVec3::new(0.4, 0.08, 0.4)), VEIL, Placed::at(foot.with_y(0.036)));
    // The lug on the deck that its last tube holds.
    out.put(rod(0.3, 0.05), IRON, Placed::at(eye).turned(kn_shell::works::across()));
}

/// The air gun over the door's skin: its barrel, its breech and tank, and the frame it hangs in; and the legs of the skin's own.
fn gun(out: &mut Works) {
    let [long, radius] = GUN;
    let upright = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
    let blue = Paint { rgb: [62, 104, 150], metal: true };
    let middle = DVec3::Y * (MUZZLE + 0.5 * long);
    out.put(rod(long, radius), STEEL, Placed::at(middle).turned(upright));
    out.put(rod(0.16, 1.5 * radius), IRON, Placed::at(DVec3::Y * (MUZZLE + long)).turned(upright));
    let top = MUZZLE + long + 0.14;
    out.put(rod(0.6, 0.14), blue, Placed::at(DVec3::new(0.0, top + 0.2, 0.0)));
    out.put(Shape::cuboid(DVec3::new(1.9, 0.12, 0.16)), IRON, Placed::at(DVec3::Y * top));
    let [x, z, under] = FRAME;
    for (x, z) in [(-x, -z), (-x, z), (x, -z), (x, z)] {
        let leg = Shape::cuboid(DVec3::new(0.07, under + 0.02, 0.07));
        out.put(leg, IRON, Placed::at(DVec3::new(x, 0.5 * under, z)));
    }
    for x in [-0.88, 0.88] {
        out.put(Shape::cuboid(DVec3::new(0.11, top, 0.11)), VEIL, Placed::at(DVec3::new(x, 0.5 * top - 0.005, 0.0)));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// How long a ram is from its foot to its eye, m.
    fn long([foot, eye]: [DVec3; 2]) -> f64 {
        (eye - foot).length()
    }

    /// Every ram's rod reaches from its barrel to what it works on, moves as the station is worked, and is drawn in once that is off.
    #[test]
    fn the_rams_follow_what_they_work_on() {
        for (station, seconds) in [
            (Station::Tip, 60),
            (Station::Alloy, 30),
            (Station::Door, 20),
            (Station::Sections, 40),
            (Station::Unheld, 40),
            (Station::Lashed, 24),
            (Station::Rigged, 20),
            (Station::Parting, 20),
            (Station::Snapping, 20),
        ] {
            let mut machine = TestingMachine::new(station);
            let first = machine.rams();
            assert!(!first.is_empty(), "{station:?}");
            let mut moved = vec![0.0_f64; first.len()];
            for _ in 0..(seconds * 60) {
                machine.frame();
                let now = machine.rams();
                assert_eq!(now.len(), first.len(), "{station:?}");
                for ((now, first), moved) in now.iter().zip(&first).zip(&mut moved) {
                    *moved = moved.max((long(*now) - long(*first)).abs());
                    let most = if station == Station::Lashed { 2.05 } else { 3.0 };
                    let least = if station == Station::Lashed { 0.40 } else { SHUT - 0.03 };
                    assert!((least..most).contains(&long(*now)), "{station:?} {}", long(*now));
                }
            }
            assert!(moved.iter().any(|m| *m > 0.02), "{station:?} {moved:?}");
        }
    }
}
