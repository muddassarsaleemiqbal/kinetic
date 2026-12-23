//! Mud that packs the grooves between a tyre's lugs (`tyres.md` §5.2 item 2): in sticky clay a slow wheel carries the
//! soil round with it, its lugs stand out of the mud by less, and it loses the shear along their sides; spun fast
//! enough, it throws the mud out.
//!
//! **Sticky:** clay with 65 to 85 % of its pores full holds to the tyre by its adhesion harder than to the ground it is
//! pulled from (the design's band, after Bekker 1969). Drier it crumbles out and wetter it flows out.
//!
//! **Thrown out:** the plug in a groove `h` deep and `s` wide is held by the soil's adhesion `c_a` on its floor and two
//! walls, `c_a (s + 2 h)` a metre of groove, and flung by the turning wheel with `ρ h s ω² r`. With the voids of a bar
//! lug tread four times as wide as deep that is `ω² r > 1.5 c_a / (ρ h)`: a tractor's rear tyre in clay clears itself
//! at 29 km/h, a light truck's at 48.
//!
//! **Left on the road:** slower than that, a hard road presses and rubs it out of the grooves bit by bit, so that a tractor leaves mud
//! for a few hundred metres from the field's gate.

use kn_terrain_soil::{SoilKind, sticks};
use kn_units::Meters;

/// A groove's width over its depth.
const WIDE: f64 = 4.0;
/// The most of the lugs' height that packed grooves take from them (`tyres.md` §5.2: up to 70 %).
const LOST: f64 = 0.7;
/// Turns in which all but `1/e` of the open groove packs, and in which the mud leaves a wheel that throws it. Choices of
/// this design: a few turns in sticky clay fill a tread, and one flings it clean.
const PACKING: f64 = 4.0;
const CLEARING: f64 = 1.0;
/// Turns on hard ground in which all but `1/e` of it is rubbed out (an estimate: 150 m for a tractor's rear wheel).
const RUBBING: f64 = 30.0;

/// How much of a tread's grooves is full of mud, 0 to 1.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Mud {
    packed: f64,
}

impl Mud {
    /// How full its grooves are.
    #[must_use]
    pub const fn packed(&self) -> f64 {
        self.packed
    }

    /// The share of the lugs' height that still stands out.
    #[must_use]
    pub fn open(&self) -> f64 {
        1.0 - LOST * self.packed
    }

    /// The least `ω² r`, m/s², that throws clay out of grooves `lugs` deep.
    #[must_use]
    pub fn thrown_at(lugs: Meters) -> f64 {
        let clay = SoilKind::Clay.params();
        let held = clay.adhesion.value() * (WIDE + 2.0) / WIDE;
        held / (clay.bank_density.value() * lugs.value().max(1e-6))
    }

    /// A step of `dt` seconds of a wheel of `radius` with lugs `lugs` high turning at `spin` rad/s, on ground of a kind
    /// at a saturation or, with none, on hard ground or off it.
    pub fn turn(&mut self, (lugs, radius): (Meters, Meters), on: Option<(SoilKind, f64)>, (spin, dt): (f64, f64)) {
        let turns = spin.abs() * dt / core::f64::consts::TAU;
        if !(lugs.value() > 0.0 && turns.is_finite()) {
            self.packed = 0.0;
            return;
        }
        if spin * spin * radius.value() > Self::thrown_at(lugs) {
            self.packed *= libm::exp(-turns / CLEARING);
        } else if on.is_some_and(|(kind, wet)| sticks(kind, wet)) {
            self.packed += (1.0 - self.packed) * (1.0 - libm::exp(-turns / PACKING));
        }
    }

    /// A step of `dt` seconds of it turning at `spin` rad/s with its load on hard ground, which rubs some of its mud out.
    pub fn rub(&mut self, (spin, dt): (f64, f64)) {
        let turns = spin.abs() * dt / core::f64::consts::TAU;
        if turns.is_finite() {
            self.packed *= libm::exp(-turns / RUBBING);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A tractor's rear tyre (0.8 m, 55 mm bars) creeping through sticky clay packs in a dozen turns and keeps its mud on
    /// the way to the road; driven at 32 km/h it throws it out in a few turns and at 25 it does not. By hand: `1.5 ×
    /// 6000 / (2000 × 0.055) = 81.8 m/s²`, `ω = 10.1 rad/s`, 8.09 m/s.
    #[test]
    fn clay_packs_a_slow_tread_and_a_fast_one_throws_it() {
        let tyre = (Meters::new(0.055), Meters::new(0.8));
        assert!((Mud::thrown_at(tyre.0) - 81.818_181).abs() < 1e-5);
        let clay = |wet| Some((SoilKind::Clay, wet));
        let roll = |mud: &mut Mud, on, speed: f64, turns: f64| {
            let spin = speed / 0.8;
            for _ in 0..1000 {
                mud.turn(tyre, on, (spin, turns * core::f64::consts::TAU / spin / 1000.0));
            }
        };
        let mut mud = Mud::default();
        roll(&mut mud, clay(0.75), 1.0, 12.0);
        assert!((mud.packed() - (1.0 - libm::exp(-3.0))).abs() < 1e-9);
        assert!((mud.open() - (1.0 - 0.7 * mud.packed())).abs() < 1e-12);
        let full = mud.packed();
        roll(&mut mud, None, 25.0 / 3.6, 50.0);
        assert_eq!(mud.packed(), full);
        roll(&mut mud, None, 32.0 / 3.6, 3.0);
        assert!((mud.packed() - full * libm::exp(-3.0)).abs() < 1e-9);
        // Clay too dry or too wet to stick, and loam, leave it clean.
        for on in [clay(0.5), clay(0.95), Some((SoilKind::Loam, 0.75))] {
            let mut mud = Mud::default();
            roll(&mut mud, on, 1.0, 20.0);
            assert_eq!(mud.packed(), 0.0);
        }
    }
}
