//! The loader's arms and Z-bar as their pins lie, in the front frame's plane from the arms' own pin: `x` ahead, `y` up, angles from `x` toward
//! `y`. The lengths are estimates of the 16 t class, found by a search over them for arms that keep the bucket level within 4° all the
//! way up, roll it back 42° at the ground and tip it 47° at the top.

use crate::machines::digger::geometry::{Point, apart, plus, turned};

/// The arms from their pin to the bucket's, and how far they go from level: the bucket's pin 0.25 m over the ground and 3.95 m.
pub const ARM: f64 = 2.70;
pub const ARM_RANGE: [f64; 2] = [-0.681, 0.834];
/// The arms' pin over the ground, m.
pub const PIN: f64 = 1.95;
/// The lift rams' pins on the frame and on the arms.
pub const LIFT_RAM: [Point; 2] = [[-0.20, -0.80], [1.60, -0.20]];
/// The tilt ram's pin on the frame; the crank's on the arms, its upper and its lower end's distances from it and the angle between them.
pub const TILT_RAM: Point = [0.20, -0.38];
pub const CRANK: Point = [1.59, 0.55];
const UPPER: f64 = 0.86;
const LOWER: f64 = 0.90;
const BEND: f64 = 2.88;
/// The link from the crank's lower end to the bucket's ear, and the ear from the bucket's pin with the floor level.
const LINK: f64 = 0.74;
const EAR: [f64; 2] = [0.44, 1.81];
/// How far the bucket tilts from level: tipped, and rolled back.
pub const TILT_RANGE: [f64; 2] = [-0.85, 1.0];
/// The tilt ram's length with the arms down and the bucket level, m.
pub const LEVEL: f64 = 1.6058;

/// The Z-bar's pins with the arms at one angle and the tilt ram at one length.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bars {
    /// The crank's pin, its upper end and its lower one.
    pub crank: [Point; 3],
    /// The bucket's ear and its pin.
    pub ear: Point,
    /// That pin.
    pub pin: Point,
    /// The bucket's floor over level.
    pub tilt: f64,
}

/// Where circles of radius `r` about `p` and `s` about `q` meet, on the left of the way from `p` to `q`.
fn meet(p: Point, r: f64, q: Point, s: f64) -> Option<Point> {
    let d = apart(p, q);
    let a = (r * r - s * s + d * d) / (2.0 * d);
    let h = r * r - a * a;
    if !(d > 0.0 && h >= 0.0) {
        return None;
    }
    let (h, u) = (libm::sqrt(h), [(q[0] - p[0]) / d, (q[1] - p[1]) / d]);
    Some([p[0] + u[0] * a - u[1] * h, p[1] + u[1] * a + u[0] * h])
}

/// The Z-bar with the arms at `arm` and the tilt ram `ram` long; none where they cannot meet so.
#[must_use]
pub fn bars(arm: f64, ram: f64) -> Option<Bars> {
    let (middle, pin) = (turned(CRANK, arm), turned([ARM, 0.0], arm));
    let upper = meet(TILT_RAM, ram, middle, UPPER)?;
    let up = libm::atan2(upper[1] - middle[1], upper[0] - middle[0]);
    let lower = plus(middle, turned([LOWER, 0.0], up + BEND));
    let ear = meet(lower, LINK, pin, EAR[0])?;
    let tilt = libm::remainder(libm::atan2(ear[1] - pin[1], ear[0] - pin[0]) - EAR[1], core::f64::consts::TAU);
    Some(Bars { crank: [middle, upper, lower], ear, pin, tilt })
}

/// The lift rams' length with the arms at `arm`.
#[must_use]
pub fn lift_ram(arm: f64) -> f64 {
    let [foot, head] = LIFT_RAM;
    apart(foot, turned(head, arm))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The arms go up with the tilt ram shut off: the bucket stays level within 4°.
    #[test]
    fn the_bucket_stays_level_all_the_way_up() {
        let [low, high] = ARM_RANGE;
        for k in 0..=20 {
            let arm = low + (high - low) * f64::from(k) / 20.0;
            let tilt = bars(arm, LEVEL).unwrap().tilt.to_degrees();
            assert!(tilt.abs() < 4.0, "{tilt}° with the arms at {:.0}°", arm.to_degrees());
        }
        // Rolled back at the ground, and tipped at the top.
        assert!(bars(low, 1.8358).unwrap().tilt.to_degrees() > 42.0);
        assert!(bars(high, 1.4258).unwrap().tilt.to_degrees() < -45.0);
    }
}
