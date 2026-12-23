//! What rushes into capacitors as they are switched on, and what it does to the contacts that switch them.
//!
//! An empty bank is a short circuit until it has filled, and only the inductance on the way to it holds it back: a series circuit of `L`, `C` and `R` on a step of voltage. Behind a transformer that is some tens of its own
//! current. Beside a bank that is already in it is the few microhenries of the bars between the two, and hundreds of times as much for a tenth of a millisecond (IEC 60831-1, annex D; IEEE Std C37.012, the
//! back-to-back case: `Î = V̂ √(C / L)`).
//!
//! A contact touches at one spot, and the current that squeezes together into it pushes the two apart, `10⁻⁷ I² ln(R / a)` (Holm, *Electric Contacts*, 4th ed., 1967, section 11: `R` the contact's radius and `a` the spot's).
//! Past what its spring has as it first touches the contacts float on their own arc, and close again on molten metal: they are welded.

use kn_math::det;
use kn_units::{Amps, Farads, Henries, Hertz, Meters, Newtons, Ohms, Seconds, Volts};

/// A bank as it is switched on.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Inrush {
    /// Each phase's capacitance, in series with what feeds it.
    pub capacitance: Farads,
    /// The inductance round the loop.
    pub inductance: Henries,
    /// The resistance round it, pre-charge resistors' included.
    pub resistance: Ohms,
}

impl Inrush {
    /// `step` switched on beside `others` that are in already, each on `lead` of its own to the bars, which `feed` reaches through its transformer: the others fill it, as far as they go, sooner than the
    /// transformer does.
    #[must_use]
    pub fn beside(step: Farads, others: Farads, (lead, feed): (Henries, Henries), resistance: Ohms) -> Self {
        let (c, o) = (step.value(), others.value());
        if o <= 0.0 {
            return Self { capacitance: step, inductance: feed + lead, resistance };
        }
        // The others' leads lie side by side; there are as many as they hold steps like this one.
        let many = (o / c.max(1e-12)).max(1.0);
        Self {
            capacitance: Farads::new(c * o / (c + o)),
            inductance: Henries::new(lead.value() * (1.0 + 1.0 / many)),
            resistance,
        }
    }

    /// Its highest current, closed on `across`: the voltage's crest and whatever the bank still held against it.
    #[must_use]
    pub fn peak(&self, across: Volts) -> Amps {
        let (l, c, r) = (self.inductance.value(), self.capacitance.value(), self.resistance.value());
        let (alpha, omega) = (r / (2.0 * l), 1.0 / det::sqrt(l * c));
        let own = across.value() / (omega * l);
        // `V / Z · e^{−α t}` when the current is highest, whichever side of critical damping it is.
        let turns = if alpha < omega {
            let rings = det::sqrt(omega * omega - alpha * alpha);
            det::atan2(rings, alpha) / rings
        } else {
            let falls = det::sqrt(alpha * alpha - omega * omega).max(1e-6 * alpha);
            0.5 * det::ln((alpha + falls) / (alpha - falls)) / falls
        };
        Amps::new(own * det::exp(-alpha * turns))
    }

    /// How fast it rings.
    #[must_use]
    pub fn rings(&self) -> Hertz {
        let omega = 1.0 / det::sqrt(self.inductance.value() * self.capacitance.value());
        Hertz::new(omega / core::f64::consts::TAU)
    }
}

/// A contactor's tips.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Tips {
    /// What presses them as they first touch: about half of what they have closed.
    pub touch: Newtons,
    /// Their radius, and the radius of the spot that they touch at.
    pub across: (Meters, Meters),
}

impl Tips {
    /// A contactor's of `rated` current (**estimate**: 0.06 N an ampere as they touch, as makers' springs come to; silver tips of 4 mm radius that touch on 0.15 mm).
    #[must_use]
    pub fn of(rated: Amps) -> Self {
        Self { touch: Newtons::new(0.06 * rated.value()), across: (Meters::new(4e-3), Meters::new(1.5e-4)) }
    }

    /// The current that blows them apart as they touch, and so welds them.
    #[must_use]
    pub fn welds(&self) -> Amps {
        let (contact, spot) = self.across;
        let narrows = det::ln((contact.value() / spot.value()).max(1.1));
        Amps::new(det::sqrt(self.touch.value() / (1e-7 * narrows)))
    }
}

/// What a bank still holds, a share of what it had when it was switched off, `after` that, through resistors that bring it to 75 V of `crest` in `within` (IEC 60831-1, 22).
#[must_use]
pub fn left(crest: Volts, within: Seconds, after: Seconds) -> f64 {
    let falls = det::ln((crest.value() / 75.0).max(1.1));
    det::exp(-falls * after.value() / within.value().max(1e-9))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// IEEE C37.012's back-to-back case by hand: 25 kvar beside 25 kvar at 400 V is 249 µF over 2 µH, and 3.63 kA at 7.1 kHz; behind a 400 kVA transformer's 60 µH alone 0.93 kA. Pre-charge resistors of 2 Ω leave 163 A, no more than
    /// `V̂ / R`. Tips of a 40 A contactor weld at 2.7 kA.
    #[test]
    fn a_bank_beside_another_welds_plain_contacts() {
        let step = Farads::new(25e3 / (3.0 * core::f64::consts::TAU * 50.0 * 230.94 * 230.94));
        let crest = Volts::new(326.6);
        let leads = (Henries::new(1e-6), Henries::new(59e-6));
        let near = Inrush::beside(step, step, leads, Ohms::new(1e-3));
        let far = Inrush::beside(step, Farads::ZERO, leads, Ohms::new(1e-3));
        let soft = Inrush::beside(step, step, leads, Ohms::new(2.0));
        let [near_a, far_a, soft_a] = [near, far, soft].map(|i| i.peak(crest).value());
        let tips = Tips::of(Amps::new(40.0)).welds().value();
        println!(
            "{near_a:.0} A at {:.0} Hz, {far_a:.0} A, {soft_a:.1} A; they weld at {tips:.0} A",
            near.rings().value()
        );
        assert!((near_a / 3_640.0 - 1.0).abs() < 0.02 && (near.rings().value() / 7_133.0 - 1.0).abs() < 0.01);
        assert!((far_a / 940.0 - 1.0).abs() < 0.02);
        assert!((0.9..1.0).contains(&(soft_a / (326.6 / 2.0))));
        assert!(near_a > tips && far_a < tips);
        // Drained for a minute it is at 75 V.
        let minute = Seconds::new(60.0);
        assert!((left(crest, minute, minute) * 326.6 - 75.0).abs() < 1e-6);
    }
}
