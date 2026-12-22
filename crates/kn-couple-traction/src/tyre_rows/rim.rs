//! A rim bent by a strike, and what it does after (`damage-wear-impacts.md` §6 item 4, `tyres.md` §3.1): a kerb or a
//! hole's far edge folds the tyre flat, the rim comes down on it, and past what the flange holds it gives there for good.
//! From then on the wheel's free radius is less by the dent each time it comes round, and its plane leans by the dent's
//! part along the axle: a shake at the wheel's own rate, the quicker it is driven the harder.
//!
//! **What it holds.** ISO 7141 drops a striker of `0.6 W + 180 kg` (`W` the wheel's rated load as a mass) 230 mm on the
//! mounted wheel's flange, whose centre may not crack while the rim may bend. The force that energy raises on the bottomed rim's
//! stiffness is what a wheel must take whole, `√(2 E K)`; it is taken to start bending at half of it (an estimate): 39 kN
//! for a car wheel of 615 kg. Past it the rim gives as a rigid-plastic flange does, by the excess over its stiffness.
//!
//! **The tyre pinched.** Between the rim and the road the folded sidewalls are cut where the rim's push on them has done
//! the work the plunger test asks a tyre to stand, 294 J for a radial 160 mm wide or more (49 CFR 571.109, Table I-C):
//! two slits, a snake's bite.

use kn_math::DVec3;
use kn_tyre::size::Generated;
use kn_units::{Newtons, Pascals, SquareMeters};

use super::Tyre;

/// The striker's mass over the wheel's rated load, and its own, kg, and its fall, m (ISO 7141).
const STRIKER: (f64, f64, f64) = (0.6, 180.0, 0.23);
const GRAVITY: f64 = 9.806_65;
/// The share of the force the test raises at which a rim starts to bend.
const BENDS: f64 = 0.5;
/// The work that cuts a pinched tyre, J, and the slits it leaves, m²: two of 60 mm by half a millimetre (an estimate).
const CUTS: f64 = 294.0;
const BITE: SquareMeters = SquareMeters::new(60e-6);
/// The dents a rim keeps apart, and how near one another two are the same, by the cosine between them: 30°.
const DENTS: usize = 4;
const NEAR: f64 = 0.866;

/// One dent.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Dent {
    /// Where on the rim, a unit vector from the wheel's centre in its own frame.
    at: DVec3,
    /// How far it is pushed in, and along the axle, m.
    depth: f64,
    aside: f64,
}

/// A rim's dents.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) struct Rim {
    dents: Vec<Dent>,
}

impl Rim {
    /// How much less the free radius is toward `down` (the wheel's frame, a unit vector), and how far the rim stands out
    /// along the axle there, m: each dent's whole at its middle, falling as the cosine squared to nothing a quarter turn
    /// off.
    pub(super) fn toward(&self, down: DVec3) -> (f64, f64) {
        self.dents.iter().fold((0.0, 0.0), |(depth, aside), d| {
            let c = d.at.dot(down).max(0.0);
            (depth + d.depth * c * c, aside + d.aside * c * c)
        })
    }

    /// Pushes it in by `depth`, and `aside` along the axle, at `at`.
    fn bend(&mut self, at: DVec3, depth: f64, aside: f64) {
        if let Some(d) = self.dents.iter_mut().find(|d| d.at.dot(at) > NEAR) {
            (d.depth, d.aside) = (d.depth + depth, d.aside + aside);
            return;
        }
        if self.dents.len() >= DENTS
            && let Some(least) = (0..self.dents.len()).min_by(|&a, &b| {
                let of = |i: usize| self.dents.get(i).map_or(0.0, |d| d.depth);
                of(a).total_cmp(&of(b))
            })
        {
            self.dents.swap_remove(least);
        }
        self.dents.push(Dent { at, depth, aside });
    }

    /// Its deepest dent, m.
    fn deepest(&self) -> f64 {
        self.dents.iter().map(|d| d.depth).fold(0.0, f64::max)
    }
}

/// The push at which the rim of a tyre of `size` starts to bend, N.
pub(super) fn yields_at(size: &Generated) -> Newtons {
    let (share, own, fall) = STRIKER;
    let energy = (share * size.rated.value() / GRAVITY + own) * GRAVITY * fall;
    Newtons::new(BENDS * libm::sqrt(2.0 * energy * size.spring.rim))
}

impl Tyre {
    /// How deep its rim's deepest dent is, m.
    #[must_use]
    pub fn dented(&self) -> f64 {
        self.rim.deepest()
    }

    /// Puts a new rim on.
    pub fn mend_rim(&mut self) {
        self.rim = Rim::default();
    }

    /// After the step: bends its rim, and cuts the tyre, where the road has pushed the one through the other harder than
    /// they hold. Only a tyre with a life of its own; nothing on soil, which gives first.
    pub(super) fn strike(&mut self) {
        if self.life.is_none() || !self.state.touching || self.state.soft {
            return;
        }
        let spring = self.size.spring;
        let deflection = spring.deflection(Newtons::new(self.state.spring), Pascals::new(self.pressure));
        let into = deflection.value() - spring.rim_travel.value();
        if into <= 0.0 {
            return;
        }
        let push = spring.rim * into;
        if 0.5 * push * into > CUTS
            && let Some(life) = self.life.as_mut()
        {
            life.pinch(BITE);
        }
        let over = push - yields_at(&self.size).value();
        if over > 0.0 {
            let depth = over / spring.rim;
            let aside = depth * (self.state.force[1] / self.state.load.max(1.0)).clamp(-1.0, 1.0);
            self.rim.bend(self.state.down, depth, aside);
        }
    }
}
