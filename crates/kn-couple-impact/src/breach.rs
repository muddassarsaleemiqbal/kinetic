//! What lets the water into a hull (`air-water-hydro.md` §6.1, `damage-wear-impacts.md` §4.2, §5): a torn sheet, a broken
//! pane, a door or a hatch as far as it stands open. Each is one of the hull's openings ([`kn_flood::Opening`]), and
//! [`Breaches::read`] gives that opening the area, the place and the height it has in the world, before the water moves.
//!
//! - **A torn sheet** ([`Fascia`]) opens by its torn triangles' area in the sheet's own face, about their centre, from their lowest corner to
//!   their highest, facing as they do, wherever its body stands on the hull.
//! - **A pane** ([`Glazing`]) opens its whole frame once it has diced, and what tore of it while its interlayer holds.
//! - **A leaf on a hinge** opens the gap at its free edge, the chord `2 b sin(θ/2)` over its height, and the two triangles
//!   above and below it, `b² sin θ` together, until the frame itself is the smaller; one that slides opens what it has
//!   slid clear of.
//!
//! A shut leaf and a whole sheet or pane pass nothing.

use kn_flood::{Flooding, Opening};
use kn_impact::Glazing;
use kn_math::{DVec3, det};
use kn_physics::{BodyId, JointId, JointMotion, World};
use kn_units::{Meters, SquareMeters};

use crate::panel::Fascia;

/// A frame in a hull: its middle in the hull's body axes (+y up), its width and its height, upright or lying in a deck.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Frame {
    /// Its middle.
    pub centre: DVec3,
    /// Its width.
    pub width: Meters,
    /// Its height, or a hatch's length.
    pub height: Meters,
    /// The way it looks out, the hull's axes; none for an upright one.
    #[serde(default)]
    pub facing: Option<DVec3>,
}

/// What stands in an opening.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Way {
    /// A sheet that may tear, by its place in the list of them.
    Sheet(usize),
    /// A pane in a frame, by its place in the list of them.
    Pane(usize, Frame),
    /// A door or hatch on `joint`, a hinge at its frame's edge or a slider across it, shut at `shut` (rad or m).
    Leaf {
        /// Its joint.
        joint: JointId,
        /// Where the joint stands shut.
        shut: f64,
        /// Its frame.
        frame: Frame,
    },
}

/// The ways into a hull and between its rooms, each driving one of its openings.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Breaches {
    /// The hull's body.
    pub hull: BodyId,
    /// Each way and the opening it drives, by its place in the hull's [`Flooding`].
    pub ways: Vec<(usize, Way)>,
}

impl Breaches {
    /// Gives each opening of `flooding` the area, place and height its way has now in `world`: the torn sheets of
    /// `sheets`, the panes of `panes`, the leaves by their joints. One whose way is shut, whole or not there passes
    /// nothing.
    pub fn read(&self, world: &World, sheets: &[Fascia], panes: &[Glazing], flooding: &mut Flooding) {
        for &(opening, way) in &self.ways {
            let now = match way {
                Way::Sheet(k) => sheets.get(k).and_then(|s| self.torn(world, s)),
                Way::Pane(k, frame) => panes.get(k).and_then(|p| broken(p, frame)),
                Way::Leaf { joint, shut, frame } => ajar(world, (joint, shut), frame),
            };
            if let Some(o) = flooding.openings_mut().get_mut(opening) {
                let shut = Open { centre: o.centre, area: 0.0, height: o.height.value(), facing: o.facing };
                now.unwrap_or(shut).give(o);
            }
        }
    }

    /// The hole torn in `sheet`, in the hull's axes.
    fn torn(&self, world: &World, sheet: &Fascia) -> Option<Open> {
        let (hull, body) = (world.pose(self.hull)?, world.pose(sheet.body)?);
        let on = hull.inverse().compose(&body);
        let (mut area, mut first, mut square) = (0.0, DVec3::ZERO, DVec3::ZERO);
        let (mut low, mut high) = (f64::INFINITY, f64::NEG_INFINITY);
        for corners in sheet.torn() {
            let [a, b, c] = corners.map(|p| on.transform_point(p));
            let normal = 0.5 * (b - a).cross(c - a);
            let one = normal.length();
            area += one;
            square += normal;
            first += (a + b + c) / 3.0 * one;
            for p in [a, b, c] {
                (low, high) = (low.min(p.y), high.max(p.y));
            }
        }
        // The dent stretches the torn sheet, not the way through its face.
        let face = sheet.cage.hole().value();
        let facing = square.try_normalize();
        // One torn in a deck or a bottom has no height to speak of: it is as long as it is wide.
        let lies = facing.is_some_and(|n| n.y.abs() > core::f64::consts::FRAC_1_SQRT_2);
        let height = if lies { det::sqrt(face) } else { high - low };
        (area > 0.0).then(|| Open { centre: first / area, area: face, height, facing })
    }
}

/// An opening as it stands: its middle in the hull's axes, its area, m², its height, m, and the way it looks out.
struct Open {
    centre: DVec3,
    area: f64,
    height: f64,
    facing: Option<DVec3>,
}

impl Open {
    fn give(self, to: &mut Opening) {
        to.centre = self.centre;
        to.area = SquareMeters::new(self.area);
        to.height = Meters::new(self.height);
        to.facing = self.facing;
    }
}

/// What is open of `pane` in `frame`.
fn broken(pane: &Glazing, frame: Frame) -> Option<Open> {
    let whole = frame.width.value() * frame.height.value();
    let area = pane.open(whole);
    // A tear is as high as it is wide; a frame without its pane is open from sill to top.
    let height = det::sqrt(area).min(frame.height.value());
    let height = if area >= whole { frame.height.value() } else { height };
    (area > 0.0).then_some(Open { centre: frame.centre, area, height, facing: frame.facing })
}

/// What is open of `frame` with its leaf on `joint`, shut at `shut`.
fn ajar(world: &World, (joint, shut): (JointId, f64), frame: Frame) -> Option<Open> {
    let (b, h) = (frame.width.value(), frame.height.value());
    let area = match world.joint_motion(joint)? {
        JointMotion::Turning { angle, .. } => {
            let off = (angle.value() - shut).abs().min(core::f64::consts::PI);
            2.0 * b * det::sin(0.5 * off) * h + b * b * det::sin(off).max(0.0)
        }
        JointMotion::Sliding { travel, .. } => (travel.value() - shut).abs() * h,
    };
    let area = area.min(b * h);
    (area > 0.0).then_some(Open { centre: frame.centre, area, height: h, facing: frame.facing })
}

#[cfg(test)]
mod tests;
