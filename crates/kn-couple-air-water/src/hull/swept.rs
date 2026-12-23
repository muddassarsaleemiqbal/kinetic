//! A hull in water that moves (`air-water-hydro.md` §3.2, §4.1): waves and streams.
//!
//! **The pressure in waves falls with depth.** The hydrostatic sum under the local surface has the waves' height and slope at
//! every depth; linear theory's pressure `ρ g η e^{−k z}` dies away under them. What that leaves over is Froude and Krylov's
//! ([`Swell::push`]).
//!
//! **The water the hull carries goes with the water round it.** With `ν_r` the hull's motion past the water, the water's reaction is
//! `−M_A dν_r/dt − C_A(ν_r) ν_r` (Fossen, *Handbook of Marine Craft Hydrodynamics and Motion Control*, 2011, §8.3), where the
//! physics, which knows the hull's own motion alone, takes `ν`. What [`swept`] adds is the difference. So a hull adrift in a
//! stream feels no Munk moment, which one towed through still water does; and a body small beside the waves is carried by `(ρ V + M_A) a`
//! (Newman, *Marine Hydrodynamics*, 1977, §2.13 and §6.17): one as heavy as the water it displaces goes just as the water does. The
//! waves turn it too: the water at its bow goes up as that at its stern goes down, and by strip theory each section answers to the water
//! at its own place, which the straight line along the hull nearest the waves' motion gives as a turn. The
//! waves a hull makes, and what its transom leaves behind, go by its motion past the water too (Salvesen, Tuck and Faltinsen,
//! *Ship motions and sea loads*, SNAME 1970: the diffraction force on a section is its added mass's and damping's on the
//! wave's own motion).

use kn_hydro::Wetted;
use kn_math::{DQuat, DVec3, det};
use kn_physics::{AddedInertia, World};
use kn_units::{KilogramsPerCubicMeter, Meters};

use super::HullBody;

/// Where along half a hull's length the waves are read, and the weights (Gauss's five points). Waves down to two thirds of its length
/// turn it as they should, and three points would give those a turn the other way.
const ALONG: [(f64, f64); 5] = [
    (-0.906_179_845_938_664, 0.118_463_442_528_094_54),
    (-0.538_469_310_105_683, 0.239_314_335_249_683_23),
    (0.0, 0.284_444_444_444_444_44),
    (0.538_469_310_105_683, 0.239_314_335_249_683_23),
    (0.906_179_845_938_664, 0.118_463_442_528_094_54),
];

/// Where across half its beam, each for half (his two).
const ACROSS: [f64; 2] = [-0.577_350_269_189_625_8, 0.577_350_269_189_625_8];

/// The moving water under a hull: what the caller samples there ([`Swell::under`]), and the waves' wavenumber for their
/// motion's fall with depth, the ocean's peak.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Swell {
    /// The water's vertical acceleration at the surface, m/s².
    pub lift: f64,
    /// The wavenumber its fall with depth goes by, rad/m.
    pub wavenumber: f64,
    /// The water's velocity in the waves at the surface, m/s: it falls with depth as their acceleration does.
    pub orbit: DVec3,
    /// How [`Swell::lift`] changes with a metre along the hull: level, and the way it points, 1/s².
    pub lifts: DVec3,
    /// How the water along the hull turns in the waves at the surface, rad/s: its velocity a metre further along is
    /// [`Swell::orbit`] and this turn's.
    pub turns: DVec3,
    /// The current it all rides on, m/s, the same at any depth.
    pub current: DVec3,
    /// How deep the still water is, m: infinite in deep water.
    pub depth: f64,
}

impl Swell {
    /// Still water.
    pub const CALM: Self = Self {
        lift: 0.0,
        wavenumber: 0.0,
        orbit: DVec3::ZERO,
        lifts: DVec3::ZERO,
        turns: DVec3::ZERO,
        current: DVec3::ZERO,
        depth: f64::INFINITY,
    };

    /// The waves of peak `wavenumber` under `hull` where it lies in `world`: the straight line along it nearest
    /// them all, over its length and beam, `sample` giving the water's vertical acceleration (m/s²) and velocity at the surface over a
    /// place. Waves shorter than it push one end up as they let the other down: they turn it, and carry it nowhere.
    #[must_use]
    pub fn under(hull: &HullBody, world: &World, wavenumber: f64, sample: impl Fn(DVec3) -> (f64, DVec3)) -> Self {
        let Some(pose) = world.pose(hull.body) else { return Self::CALM };
        let (low, high) = hull.bounds();
        let (middle, half) = (0.5 * (low + high), 0.5 * (high - low));
        let mut felt = Self { wavenumber, ..Self::CALM };
        // How the lift and the velocity change with half its length.
        let (mut rises, mut change) = (0.0, DVec3::ZERO);
        for (along, weight) in ALONG {
            for across in ACROSS {
                let at = middle + DVec3::new(half.x * along, 0.0, half.z * across);
                let (lift, orbit) = sample(pose.position + pose.rotation * at);
                let weight = 0.5 * weight;
                (felt.lift, felt.orbit) = (felt.lift + weight * lift, felt.orbit + orbit * weight);
                // The mean of `along²` is a third.
                let slope = 3.0 * along * weight;
                (rises, change) = (rises + slope * lift, change + orbit * slope);
            }
        }
        let ahead = pose.rotation * DVec3::X;
        let Some(level) = DVec3::new(ahead.x, 0.0, ahead.z).try_normalize().filter(|_| half.x > 0.0) else {
            return felt;
        };
        // At the body's own centre, which need not be its shell's middle.
        let off = middle.x / half.x;
        (felt.lift, felt.orbit) = (felt.lift - rises * off, felt.orbit - change * off);
        (felt.lifts, felt.turns) = (level * (rises / half.x), ahead.cross(change / half.x));
        felt
    }

    /// How much of the waves' motion is left at the wetted volume's centre: `e^{−k d}`.
    fn left(self, wetted: &Wetted, surface: &impl Fn(DVec3) -> Meters) -> f64 {
        let depth = (surface(wetted.centre).value() - wetted.centre.y).max(0.0);
        det::exp(-self.wavenumber.max(0.0) * depth)
    }

    /// The water's velocity at the body's centre, as deep as the wetted volume's is, and how it turns there.
    pub(super) fn flow_at(self, wetted: &Wetted, surface: &impl Fn(DVec3) -> Meters) -> (DVec3, DVec3) {
        if self.orbit == DVec3::ZERO && self.turns == DVec3::ZERO {
            return (self.current, DVec3::ZERO);
        }
        let left = self.left(wetted, surface);
        (self.current + self.orbit * left, self.turns * left)
    }

    /// Froude–Krylov's push on the wetted volume `wetted` beyond the hydrostatic sum under the local surface (Newman, *Marine
    /// Hydrodynamics*, 1977; Fossen 2011): a force, and its moment about the body's centre at `position`.
    ///
    /// Upward, that sum already holds the waves' height; what it leaves out is the pressure's fall with depth, the Smith effect,
    /// `ρ V a e^{−k d}` at the centre of buoyancy's depth `d`, so a wall-sided hull of draft `T` under a crest `η` feels
    /// `ρ g A η (1 − k T e^{−kT/2})` in all, linear theory's `ρ g A η e^{−kT}` to second order in `kT`. Level, the sum has the
    /// surface's slope over the whole displaced volume, `−ρ g ∇η` a cubic metre, which is `ρ` times the surface water's own acceleration
    /// at any depth of sea; at `d` only `e^{−k d}` of it is left. Both change along the hull, and so turn it: the first by the
    /// `spread` of what it displaces, the mean square of its distance along the hull.
    pub(super) fn push(
        self,
        wetted: &Wetted,
        (position, spread): (DVec3, f64),
        density: KilogramsPerCubicMeter,
        surface: &impl Fn(DVec3) -> Meters,
    ) -> (DVec3, DVec3) {
        let mass = density.value() * wetted.volume.value();
        if mass <= 0.0 || self.wavenumber <= 0.0 && self.lift == 0.0 && self.lifts == DVec3::ZERO {
            return (DVec3::ZERO, DVec3::ZERO);
        }
        let left = self.left(wetted, surface);
        let level = DVec3::new(wetted.force.x, 0.0, wetted.force.z);
        let arm = wetted.centre - position;
        let push = DVec3::Y * ((self.lift + self.lifts.dot(arm)) * left * mass) + level * (left - 1.0);
        let yaw = (wetted.moment.y - arm.cross(level).y) * (left - 1.0);
        (push, arm.cross(push) + self.lifts.cross(DVec3::Y) * (spread * left * mass) + DVec3::Y * yaw)
    }
}

/// What the water a hull carries, `added`, does to it beyond what the physics gives it, its body at `rotation` moving and turning at
/// `[v, w]` in water that does at `[flow, spin]` and gathers speed at `gathers`: a force and a moment about its centre. World axes
/// throughout.
pub(super) fn swept(
    added: &AddedInertia,
    rotation: DQuat,
    [v, w]: [DVec3; 2],
    [flow, spin]: [DVec3; 2],
    gathers: [DVec3; 2],
) -> (DVec3, DVec3) {
    if [flow, spin, gathers[0], gathers[1]] == [DVec3::ZERO; 4] {
        return (DVec3::ZERO, DVec3::ZERO);
    }
    let back = rotation.inverse();
    let [v, w, flow, spin] = [v, w, flow, spin].map(|x| back * x);
    let [sway, spun] = gathers.map(|x| back * x);
    // The water's velocity and its turning as the turning hull sees them change.
    let (push, twist) = added.momentum(sway - w.cross(flow), spun - w.cross(spin));
    let (all, all_about) = kirchhoff(added, v, w);
    let (past, past_about) = kirchhoff(added, v - flow, w - spin);
    (rotation * (push + all - past), rotation * (twist + all_about - past_about))
}

/// Kirchhoff's `ω × p` and `v × p + ω × l`, body axes: what moving at `(v, w)` takes of the water a body carries (Fossen 2011, eq.
/// 6.43).
pub(super) fn kirchhoff(added: &AddedInertia, v: DVec3, w: DVec3) -> (DVec3, DVec3) {
    let (p, l) = added.momentum(v, w);
    (w.cross(p), v.cross(p) + w.cross(l))
}
