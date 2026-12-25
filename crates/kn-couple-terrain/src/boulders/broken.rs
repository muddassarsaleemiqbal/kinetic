//! Stones broken: by a breaker's blows, and by a charge in a hole drilled in one (`terrain.md` §3.9).
//!
//! **Blows.** What it takes to break rock is Bond's: from pieces of a size `F` to pieces of a size `P`, `W = 10 W_i (1/√P − 1/√F)`, `P` and
//! `F` in micrometres (Bond, "Crushing and grinding calculations", *British Chemical Engineering* 6, 1961), with granite's work
//! index `W_i` of 14.39 kWh a short ton. A stone struck keeps count of what it has taken, and once that is what halving it takes, it
//! splits across its longest side. The law is a crusher's, whose losses are in the index; a chisel's on one stone are taken
//! as the same.
//!
//! **A charge** of `Q` kg leaves pieces of the mean size `X = A (V/Q)^0.8 Q^(1/6) (115/E)^(19/30)`, cm, of a stone of `V` m³ (Kuznetsov, "The mean diameter of
//! the fragments formed by blasting of rock", *Soviet Mining Science* 9(2), 1973; Cunningham, "The Kuz-Ram model for prediction of fragmentation
//! from blasting", 1983), `A` 13 for hard rock with few fissures and `E` its strength by weight against ANFO's 100 (TNT is 115). It is halved
//! until its pieces are that size. That they fly is not modelled.
//!
//! Nothing is broken smaller than [`LEAST`]: that is gravel, which no machine meets piece by piece.

use kn_math::DVec3;
use kn_math::noise::uniform;
use kn_physics::{BodyDesc, BodyId, Pose, Shape, World};
use kn_units::{Joules, Kilograms, Meters};

use super::dug::{Boulders, Dug, ROCK};
use super::paving::Slab;
use crate::Rest;

/// Granite's work index, kWh a short ton, and those in J/kg.
const WORK: f64 = 14.39;
const PER_TON: f64 = 3.6e6 / 907.184_74;
/// Kuznetsov's rock factor for hard rock with few fissures.
const HARD: f64 = 13.0;
/// The least piece a stone breaks into, by the side of the cube it would make, m.
const LEAST: f64 = 0.1;
/// How far from its middle a stone splits at the most, as a share of its longest side: rock has its own seams (an estimate).
const ASIDE: f64 = 0.1;

/// What halving a stone of `size` (the side of the cube it would make) takes, by Bond's law.
#[must_use]
pub fn halving(size: Meters) -> Joules {
    let coarse = size.value().max(1e-6) * 1e6;
    let fine = coarse / libm::cbrt(2.0);
    let each = 10.0 * WORK * PER_TON * (1.0 / libm::sqrt(fine) - 1.0 / libm::sqrt(coarse));
    Joules::new(each * ROCK.value() * size.value() * size.value() * size.value())
}

/// The mean size of the pieces that a charge of `charge`, `strength` by weight against ANFO's 100, leaves of a stone of `volume` m³, by
/// Kuznetsov's law; infinite for none.
#[must_use]
pub fn fragments(volume: f64, charge: Kilograms, strength: f64) -> Meters {
    let (q, e) = (charge.value(), strength);
    if q <= 0.0 || e <= 0.0 {
        return Meters::new(f64::INFINITY);
    }
    let cm = HARD * libm::pow(volume.max(0.0) / q, 0.8) * libm::pow(q, 1.0 / 6.0) * libm::pow(115.0 / e, 19.0 / 30.0);
    Meters::new(0.01 * cm)
}

impl Boulders {
    /// A blow that puts `energy` into the stone dug up that is `body`. The pieces it is in after, where that broke it; none where it did
    /// not, or it is no stone of these.
    pub fn strike(&mut self, world: &mut World, body: BodyId, energy: Joules) -> Vec<BodyId> {
        let Some(i) = self.dug.iter().position(|d| d.body == body) else { return Vec::new() };
        let Some(stone) = self.dug.get_mut(i) else { return Vec::new() };
        stone.struck += energy.value().max(0.0);
        if stone.size() < kn_math::det::cbrt(2.0) * LEAST || stone.struck < halving(Meters::new(stone.size())).value() {
            return Vec::new();
        }
        let whole = self.dug.remove(i);
        self.halve(world, whole)
    }

    /// A charge of `charge`, `strength` by weight against ANFO's 100, gone off in a hole in the stone dug up that is `body`: the pieces it is
    /// in after, or none where it held.
    pub fn blast(&mut self, world: &mut World, body: BodyId, charge: Kilograms, strength: f64) -> Vec<BodyId> {
        let Some(size) = self.dug.iter().find(|d| d.body == body).map(Dug::size) else { return Vec::new() };
        // Halved, its pieces lie about the mean on either side of it by a sixth of an octave of volume.
        let most = fragments(size * size * size, charge, strength).value().max(LEAST) * libm::pow(2.0, 1.0 / 6.0);
        let (mut left, mut done) = (vec![body], Vec::new());
        while let Some(piece) = left.pop() {
            let Some(i) = self.dug.iter().position(|d| d.body == piece) else { continue };
            if self.dug.get(i).is_none_or(|d| d.size() <= most) {
                done.push(piece);
                continue;
            }
            let whole = self.dug.remove(i);
            left.extend(self.halve(world, whole));
        }
        if done == [body] {
            done.clear();
        }
        done.sort_unstable();
        done
    }

    /// `whole` split across its longest side in two, near its middle.
    fn halve(&mut self, world: &mut World, whole: Dug) -> Vec<BodyId> {
        let h = whole.half;
        let axis = if h.x >= h.y && h.x >= h.z {
            DVec3::X
        } else if h.y >= h.z {
            DVec3::Y
        } else {
            DVec3::Z
        };
        let long = h.dot(axis);
        self.breaks = self.breaks.wrapping_add(1);
        let seam = long * 2.0 * ASIDE * (2.0 * uniform(self.seed, self.breaks, 0, 7) - 1.0);
        self.part(world, whole, axis, seam)
    }

    /// `whole` in two, across its own `axis` `seam` metres along it from its middle, each piece going on as that part of it went.
    pub(super) fn part(&mut self, world: &mut World, whole: Dug, axis: DVec3, seam: f64) -> Vec<BodyId> {
        let (Some(pose), Some((v, w))) = (world.pose(whole.body), world.velocity(whole.body)) else {
            return Vec::new();
        };
        let (h, made) = (whole.half, whole.material());
        let long = h.dot(axis);
        world.remove_body(whole.body);
        let mut out = Vec::new();
        for (from, to) in [(-long, seam), (seam, long)] {
            let half = h - axis * long + axis * (0.5 * (to - from));
            let arm = pose.rotation * (axis * (0.5 * (from + to)));
            let place = Pose::new(pose.position + arm, pose.rotation);
            let shape = Shape::cuboid(half * 2.0);
            let going = (v + w.cross(arm), w);
            let desc =
                BodyDesc { velocity: going.0, angular_velocity: going.1, ..BodyDesc::dynamic(shape, made, place) };
            let Ok(body) = world.add_body(&desc) else { continue };
            if let Some(rest) = Rest::new(body, shape, made.friction) {
                let slab = whole.slab.map(Slab::piece);
                self.dug.push(Dug { body, rest: rest.through_loose(), half, floor: whole.floor, struck: 0.0, slab });
                out.push(body);
            }
        }
        out
    }
}
