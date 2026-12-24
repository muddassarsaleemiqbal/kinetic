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
        let (held, p, high) = (held.value().max(0.0), ground.value(), self.high.value().max(0.0));
        let share = self.share.clamp(0.0, 1.0);
        let own = self.own(law, held);
        let carries = |lugs: f64, tread: f64| {
            share * law.pressure(self.high, Meters::new(lugs + own)).value()
                + (1.0 - share) * law.pressure(self.tread, Meters::new(tread)).value()
        };
        if share <= 0.0 || high <= 0.0 {
            let deep = law.sinkage(self.tread, ground).value().max(held);
            return [Meters::new(deep); 2];
        }
        if carries(held + high, 0.0) >= p {
            // They carry it by themselves, the tread between them clear of the ground.
            let deep = (law.sinkage(self.high, Pascals::new(p / share)).value() - own).max(held);
            return [Meters::new(held), Meters::new(deep.min(held + high))];
        }
        if carries(held + high, held) >= p {
            return [Meters::new(held), Meters::new(held + high)];
        }
        // The two curves' sum rises steadily: Newton's step from the smooth tread's own depth, within what is known to be too little and enough. It goes no
        // deeper than that, though lugs too narrow for this soil carry less than their share there.
        let k = [self.high, self.tread].map(|b| law.modulus(b));
        let (mut from, mut to) = (held, law.sinkage(self.tread, ground).value().max(held));
        let mut deep = to;
        if carries(to + high, to) <= p {
            return [Meters::new(to), Meters::new(to + high)];
        }
        for _ in 0..STEPS {
            let feet = deep + high + own;
            let each = [share * k[0] * libm::pow(feet, law.n), (1.0 - share) * k[1] * libm::pow(deep.max(0.0), law.n)];
            let over = each[0] + each[1] - p;
            if over < 0.0 {
                from = deep;
            } else {
                to = deep;
            }
            let next = deep - over / (law.n * (each[0] / feet + each[1] / deep));
            if (next - deep).abs() <= NEAR * to {
                break;
            }
            // A step that leaves what is known, or is none for a curve with no slope, halves it.
            deep = if next > from && next < to { next } else { 0.5 * (from + to) };
        }
        [Meters::new(deep), Meters::new(deep + high)]
    }

    /// How much deeper on their own curve than on the tread's the lugs have the pressure that ground `held` deep has yielded to, m.
    fn own(&self, law: &Bekker, held: f64) -> f64 {
        law.sinkage(self.high, law.pressure(self.tread, Meters::new(held))).value() - held
    }

    /// The work, J/m² of the tread's track, that they take over what a smooth tread takes there.
    #[must_use]
    pub fn work(&self, law: &Bekker, held: Meters, ground: Pascals) -> f64 {
        let [tread, lugs] = self.stand(law, held, ground);
        let held = held.value().max(0.0);
        let own = self.own(law, held);
        let under = |width: Meters, from: f64, to: f64| {
            let n1 = law.n + 1.0;
            law.modulus(width) * (libm::pow(to.max(from), n1) - libm::pow(from, n1)) / n1
        };
        let share = self.share.clamp(0.0, 1.0);
        let smooth = under(self.tread, held, law.sinkage(self.tread, ground).value());
        let feet = under(self.high, held + own, lugs.value() + own);
        (share * feet + (1.0 - share) * under(self.tread, held, tread.value()) - smooth).max(0.0)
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
                    let own = lugs.own(&law, held.value());
                    let has = 0.21 * law.pressure(lugs.high, Meters::new(feet.value() + own)).value()
                        + 0.79 * law.pressure(lugs.tread, tread).value();
                    assert!((has / p - 1.0).abs() < 1e-12, "{soil:?} at {p}, pressed at {pressed}: {has}");
                    both += 1;
                }
            }
        }
        assert!(both > 300, "{both}");
    }
}
