//! What a tread's lugs cost it on soil (`docs/decisions.md` §986). A rubber lug stands on a fifth of a tractor's tread and is pressed in first. Where the ground is firm enough to
//! carry the tread between them, the lugs still go in, by their height or until they carry the load by themselves, and every length of track is dented anew. That work is there on ground that
//! traffic has pressed as hard as the tyre presses, where the tread itself leaves no rut and so meets no compaction resistance of its own.
//!
//! Both parts are plates on Bekker's soil, the tread at its width and the lugs at theirs. Soil that has yielded to a pressure yields again only past it, whatever plate presses it, so
//! the lugs start up their own curve from where that has the pressure the ground remembers. With the tread `z` deep and the lugs `u` under it, `f p_l + (1 − f) p_b(z)` is the tyre's ground pressure,
//! `f` the lugs' share of the tread. The work is the area under each part's curve from there (Bekker 1956; Wong 2008, eq. 2.49).
//! The mean of the floor, dents and all, lies within a millimetre or so of where a smooth tread's does, so the rut stays the smooth tread's.

use kn_terrain_soil::Bekker;
use kn_units::{Meters, Pascals};

/// The most steps to where the two carry the load, and the share of a depth at which the next step is no step. Four or five are usual.
const STEPS: u32 = 40;
const NEAR: f64 = 1e-13;

/// The lugs of a tread.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lugs {
    /// The tread's width.
    pub tread: Meters,
    /// How far they stand out of it; they are taken as wide as they are high.
    pub high: Meters,
    /// The share of the tread they stand on.
    pub share: f64,
}

impl Lugs {
    /// How deep the tread and its lugs stand under the virgin ground in soil of `law` that has yielded to `held`, the tyre pressing it with `ground`.
    #[must_use]
    pub fn stand(&self, law: &Bekker, held: Meters, ground: Pascals) -> [Meters; 2] {
        let dug = Dug::new(self, law, held);
        dug.stand(self, ground).map(|d| Meters::new(d.0))
    }

    /// The work, J/m² of the tread's track, that they take over what a smooth tread takes there.
    #[must_use]
    pub fn work(&self, law: &Bekker, held: Meters, ground: Pascals) -> f64 {
        let dug = Dug::new(self, law, held);
        let [tread, lugs] = dug.stand(self, ground);
        // The area under a curve from where the ground has yielded to, `z^{n + 1}` of each depth and its power.
        let n1 = law.n + 1.0;
        let under = |k: f64, (from, low): (f64, f64), (to, high): (f64, f64)| {
            if to > from { k * (to * high - from * low) / n1 } else { 0.0 }
        };
        let share = self.share.clamp(0.0, 1.0);
        let [feet_from, tread_from] = [(dug.held.0 + dug.own, dug.feet), dug.held];
        let smooth = under(dug.k[1], tread_from, dug.smooth(ground));
        let feet = under(dug.k[0], feet_from, (lugs.0 + dug.own, lugs.1));
        (share * feet + (1.0 - share) * under(dug.k[1], tread_from, tread) - smooth).max(0.0)
    }
}

/// A tread and its lugs on ground that has yielded: a depth goes with its power `z^n`, which the pressure there and the work to it both ask for.
struct Dug {
    /// The soil's exponent.
    n: f64,
    /// Its moduli under a lug and under the tread.
    k: [f64; 2],
    /// How deep the ground has yielded under the tread.
    held: (f64, f64),
    /// How much deeper on their own curve than on the tread's the lugs have the pressure that the ground has yielded to, m, and the power there.
    own: f64,
    feet: f64,
}

impl Dug {
    fn new(lugs: &Lugs, law: &Bekker, held: Meters) -> Self {
        let (n, k, held) = (law.n, [lugs.high, lugs.tread].map(|b| law.modulus(b)), held.value().max(0.0));
        let power = libm::pow(held, n);
        let wider = if k[0] > 0.0 { k[1] / k[0] } else { 0.0 };
        let feet = power * wider;
        let own = if feet > 0.0 && n > 0.0 { held * libm::pow(wider, 1.0 / n) } else { 0.0 } - held;
        Self { n, k, held: (held, power), own, feet }
    }

    /// Where a curve of modulus `k` reaches `p`: none for no pressure, or a soil that carries nothing.
    fn reach(&self, k: f64, p: f64) -> (f64, f64) {
        if p > 0.0 && k > 0.0 && self.n > 0.0 { (libm::pow(p / k, 1.0 / self.n), p / k) } else { (0.0, 0.0) }
    }

    /// How deep a smooth tread stands that presses with `ground`.
    fn smooth(&self, ground: Pascals) -> (f64, f64) {
        self.reach(self.k[1], ground.value())
    }

    /// The deeper of `at` and where the ground has yielded to.
    fn past_held(&self, at: (f64, f64)) -> (f64, f64) {
        if at.0 > self.held.0 { at } else { self.held }
    }

    /// How deep the tread and its lugs stand, each with its power, the lugs' on their own curve.
    fn stand(&self, lugs: &Lugs, ground: Pascals) -> [(f64, f64); 2] {
        let (held, p, high) = (self.held, ground.value(), lugs.high.value().max(0.0));
        let share = lugs.share.clamp(0.0, 1.0);
        let whole = self.past_held(self.smooth(ground));
        if share <= 0.0 || high <= 0.0 {
            return [whole; 2];
        }
        let power = |lugs: f64| if lugs + self.own > 0.0 { libm::pow(lugs + self.own, self.n) } else { 0.0 };
        let carries = |lugs: f64, tread: f64| share * self.k[0] * lugs + (1.0 - share) * self.k[1] * tread;
        let bottom = (held.0 + high, power(held.0 + high));
        if carries(bottom.1, 0.0) >= p {
            // They carry it by themselves, the tread between them clear of the ground.
            let (deep, power) = self.reach(self.k[0], p / share);
            let deep = deep - self.own;
            return if deep <= held.0 {
                [held, (held.0, self.feet)]
            } else if deep < bottom.0 {
                [held, (deep, power)]
            } else {
                [held, bottom]
            };
        }
        if carries(bottom.1, held.1) >= p {
            return [held, bottom];
        }
        // The two curves' sum rises steadily: Newton's step from the smooth tread's own depth, within what is known to be too little and enough. It goes no
        // deeper than that, though lugs too narrow for this soil carry less than their share there.
        let (mut from, mut to) = (held.0, whole.0);
        let mut deep = whole;
        let mut feet = power(whole.0 + high);
        if carries(feet, deep.1) <= p {
            return [whole, (whole.0 + high, feet)];
        }
        for _ in 0..STEPS {
            let each = [share * self.k[0] * feet, (1.0 - share) * self.k[1] * deep.1];
            let over = each[0] + each[1] - p;
            if over < 0.0 {
                from = deep.0;
            } else {
                to = deep.0;
            }
            let next = deep.0 - over / (self.n * (each[0] / (deep.0 + high + self.own) + each[1] / deep.0));
            if (next - deep.0).abs() <= NEAR * to {
                break;
            }
            // A step that leaves what is known, or is none for a curve with no slope, halves it.
            let at = if next > from && next < to { next } else { 0.5 * (from + to) };
            deep = (at, libm::pow(at.max(0.0), self.n));
            feet = power(at + high);
        }
        [deep, (deep.0 + high, feet)]
    }
}

#[cfg(test)]
mod tests {
    use kn_terrain_soil::SoilKind;

    use super::*;

    /// A tractor's rear tyre, 0.54 m of tread with 55 mm lugs on 21 % of it, at 180 kPa on 0.45 m of loam, 43.7 kN of load. On loam that traffic has pressed at 200 kPa the tread between the
    /// lugs rests on the ground and the lugs go in by their height, from the 93 mm at which a plate as narrow as they are has 200 kPa. That takes `0.21 k (0.148^1.7 − 0.093^1.7) / 1.7`, 0.034 of the
    /// load, and with the 0.016 of its rubber 0.050, where ASABE D497.5 has `1 / B_n + 0.04`, 0.0525 on hard soil (`B_n = 80`). On loam that no wheel has pressed they cost a hundredth, for the
    /// smooth tread has most of that work to do too; and on ground rolled harder than they press, 857 kPa, nothing.
    #[test]
    fn lugs_make_up_a_tractors_drag_on_firm_soil() {
        let lugs = Lugs { tread: Meters::new(0.54), high: Meters::new(0.055), share: 0.21 };
        let (p, load) = (180e3, 180e3 * 0.54 * 0.45);
        let law = SoilKind::Loam.params().sinkage;
        let cost = |pressed: f64| {
            let held = law.sinkage(lugs.tread, Pascals::new(pressed));
            let [tread, feet] = lugs.stand(&law, held, Pascals::new(p)).map(|z| 1e3 * (z.value() - held.value()));
            let share = lugs.work(&law, held, Pascals::new(p)) * lugs.tread.value() / load;
            println!("pressed at {pressed}: tread {tread:.1} mm, lugs {feet:.1} mm deeper, {share:.4}");
            (tread, feet, share)
        };
        let (tread, feet, share) = cost(200e3);
        // Reece's `(b / 0.25)^(1 − n)` on a plate narrower than 0.25 m.
        let k = 5.27e3 / 0.055 + 1515e3 * (0.055_f64 / 0.25).powf(0.3);
        let z: f64 = (200e3 / k).powf(1.0 / 0.7);
        let hand = 0.21 * k * ((z + 0.055).powf(1.7) - z.powf(1.7)) / 1.7 * 0.54 / load;
        assert!(
            tread.abs() < 1e-6 && (feet - 55.0).abs() < 1e-6 && (share / hand - 1.0).abs() < 1e-6,
            "{share}, {hand}"
        );
        let standard = 1.0 / 80.0 + 0.04;
        assert!(((share + 0.016) / standard - 1.0).abs() < 0.1, "{share}");
        let (_, _, fresh) = cost(0.0);
        assert!((0.005..0.02).contains(&fresh), "{fresh}");
        let (_, feet, road) = cost(900e3);
        assert!(feet < 1e-6 && road < 1e-9, "{road}");
    }

    /// Where the lugs do not carry it alone and the tread stands less deep than a smooth one, they and the tread have the tyre's pressure between them to the twelfth digit, on every soil, at any pressure and on ground
    /// that has yielded to any less.
    #[test]
    fn lugs_and_tread_carry_the_tyre_between_them() {
        let lugs = Lugs { tread: Meters::new(0.54), high: Meters::new(0.055), share: 0.21 };
        let mut both = 0;
        for soil in SoilKind::ALL {
            let law = soil.params().sinkage;
            for p in (1..60).map(|i| 1e4 * f64::from(i)) {
                for pressed in [0.0, 0.3 * p, 0.9 * p, 0.999 * p] {
                    let held = law.sinkage(lugs.tread, Pascals::new(pressed));
                    let [tread, feet] = lugs.stand(&law, held, Pascals::new(p));
                    let smooth = law.sinkage(lugs.tread, Pascals::new(p));
                    if tread <= held || tread >= smooth || feet.value() < tread.value() + 0.055 {
                        continue;
                    }
                    let own = Dug::new(&lugs, &law, held).own;
                    let has = 0.21 * law.pressure(lugs.high, Meters::new(feet.value() + own)).value()
                        + 0.79 * law.pressure(lugs.tread, tread).value();
                    assert!((has / p - 1.0).abs() < 1e-12, "{soil:?} at {p}, pressed at {pressed}: {has}");
                    both += 1;
                }
            }
        }
        assert!(both > 300, "{both}");
    }

    /// The work is the area under each part's curve from where the ground has yielded to its depth, less the smooth tread's, by the
    /// law's own pressures summed over two thousand slices.
    #[test]
    fn the_work_is_the_area_under_the_curves() {
        let lugs = Lugs { tread: Meters::new(0.54), high: Meters::new(0.055), share: 0.21 };
        let mut some = 0;
        for soil in SoilKind::ALL {
            let law = soil.params().sinkage;
            for p in [4e4, 1.1e5, 1.8e5, 3e5] {
                for pressed in [0.05 * p, 0.6 * p, 0.95 * p, 1.3 * p, 6.0 * p] {
                    let held = law.sinkage(lugs.tread, Pascals::new(pressed));
                    let [tread, feet] = lugs.stand(&law, held, Pascals::new(p)).map(|z| z.value());
                    let own = Dug::new(&lugs, &law, held).own;
                    let from = law.pressure(lugs.high, Meters::new(held.value() + own)).value();
                    assert!((from / pressed - 1.0).abs() < 1e-12, "{soil:?} pressed at {pressed}: {from}");
                    let under = |width: Meters, from: f64, to: f64| {
                        // In slices that grow from where the curve starts, for it is steep there.
                        let each = |s: f64| {
                            let z = from + (to - from) * s * s * s;
                            3.0 * s * s * (to - from) * law.pressure(width, Meters::new(z)).value()
                        };
                        if to > from { crate::reference::simpson(each, 0.0, 1.0, 2000) } else { 0.0 }
                    };
                    let smooth = under(lugs.tread, held.value(), law.sinkage(lugs.tread, Pascals::new(p)).value());
                    let hand = 0.21 * under(lugs.high, held.value() + own, feet + own)
                        + 0.79 * under(lugs.tread, held.value(), tread)
                        - smooth;
                    let work = lugs.work(&law, held, Pascals::new(p));
                    let least = 1e-7 * (smooth + hand.abs());
                    assert!((work - hand.max(0.0)).abs() <= least, "{soil:?} at {p}, {pressed}: {work}, {hand}");
                    some += u32::from(work > 0.0);
                }
            }
        }
        assert!(some > 60, "{some}");
    }
}
