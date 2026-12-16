//! The rope's end on its drum: once the drum has paid out all it held, the rope is held by its end, made fast to the
//! drum (a drum's dead end is clamped to it; ISO 4308-1 and EN 13001-3-2 require dead turns before it).
//!
//! A drum turned on past that pays out nothing: its turning carries the end round with it, a point of the drum's,
//! so the rope pulls on the drum at that point, as on any point it is made fast to. For its first half turn past
//! the end that is exact (the end swings down past where the rope left the rim, letting the load down by up to the
//! drum's radius, then back up); further on, a real rope would wrap the drum the other way and its load rise, which
//! this does not follow, but the end stays a point the rope pulls, so the drum and its load still only exchange
//! energy. Turned back, the end returns to where the rope leaves the rim, and the rope winds on again. The end's angle
//! past that point is read from both: the drum turning and the far end swinging move it alike, and a swing that carries
//! the leaving point past the end wraps rope onto the drum, as rope wraps any rim (`rope.rs`); a body moved from
//! outside winds nothing ([`Rope::forget`]). Without its end the drum's surface turning read as rope paid out when
//! none was left: the drum spun on under the rope's whole tension, gaining energy from nothing, while its load hung
//! where it was (the round 9 review, finding 1).

use kn_body::Pose;
use kn_math::{DQuat, DVec3};

use super::{Place, Rope};
use crate::tangent::signed_angle;

/// The rope's end made fast to its drum (see the module).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Clamp {
    /// Where, in the drum's frame.
    pub at: DVec3,
    /// How far the drum has turned it past where the rope would leave the rim, rad, kept through each reading.
    past: f64,
    /// That angle as last read, in `(−π, π]`.
    raw: f64,
    /// Whether the next reading is taken afresh, its angle kept: a body of the rope was moved from outside
    /// ([`Rope::forget`]), and its move is not the end swinging round the drum.
    rebase: bool,
}

impl<B: Copy> Rope<B> {
    /// Makes the rope's end fast to its drum, which has turned `beyond` (m, at its radius) past paying out the last
    /// of its rope: the end lies that far on from where the rope leaves the rim now (`radial`, the drum's frame).
    pub(super) fn clamp_end(&mut self, radial: DVec3, radius: f64, beyond: f64) {
        let Some(node) = self.nodes.first_mut() else { return };
        let Place::Rim { centre, axis, sense, .. } = node.place else { return };
        let past = if radius > 0.0 { beyond / radius } else { 0.0 };
        let ahead = DQuat::from_axis_angle((axis * sense).normalize_or(DVec3::Z), past) * radial;
        self.clamp = Some(Clamp { at: centre + ahead * radius, past, raw: past, rebase: false });
        node.last = [None; 2];
    }

    /// Follows the clamped end round the drum: how far past the rope's leaving point it now lies; turned back behind
    /// that point, the end lets go and the rope it passes winds onto the drum.
    pub(super) fn follow_clamp(&mut self, pose: &impl Fn(B) -> Pose) {
        let Some(c) = self.clamp else { return };
        let Some(node) = self.nodes.first().copied() else { return };
        let Place::Rim { centre, axis, sense, .. } = node.place else { return };
        let (Some(circle), Some(b)) = (self.rim(0, pose), self.segments.first().map(|s| s.span.b)) else { return };
        let inverse = pose(node.body).rotation.inverse();
        let leaving = inverse * circle.radial(circle.tangent(b, true));
        let d = c.at - centre;
        let end = (d - axis * d.dot(axis)).normalize_or(leaving);
        let raw = signed_angle(leaving, end, axis * sense);
        if c.rebase {
            // Moved from outside: the move winds nothing (the round 11 review, finding 2: a hook teleported down the
            // drum's side read as the end swinging past the rope's leaving point, and wound 0.25 m onto the drum).
            self.clamp = Some(Clamp { raw, rebase: false, ..c });
            return;
        }
        let mut turned = raw - c.raw;
        if turned > core::f64::consts::PI {
            turned -= core::f64::consts::TAU;
        } else if turned < -core::f64::consts::PI {
            turned += core::f64::consts::TAU;
        }
        let past = c.past + turned;
        if past > 0.0 {
            self.clamp = Some(Clamp { past, raw, rebase: false, ..c });
            return;
        }
        self.clamp = None;
        let wound = -self.give(0, past * circle.radius);
        if let Some(spool) = self.spool.as_mut() {
            spool.length += wound;
        }
        if let Some(n) = self.nodes.first_mut() {
            n.last = [None; 2];
        }
    }
}

impl Clamp {
    /// Takes the next reading afresh, keeping how far past the end lies (a body of the rope was moved from outside).
    pub(super) fn rebase(&mut self) {
        self.rebase = true;
    }
}
