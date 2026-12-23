//! A round bale out of its chamber: held in by its net, on the ground (`docs/decisions.md` §989).

use kn_units::{Kilograms, Meters, NewtonsPerMeter, Pascals};

use crate::{Chamber, Crop};

/// The net that is wrapped around a bale: knitted polyethylene, by what one layer of it holds.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Net {
    /// What a metre's width of one layer breaks at, N/m.
    pub breaks: NewtonsPerMeter,
    /// How far it has stretched by then.
    pub stretches: f64,
    /// How far its brake has stretched it as it goes on.
    pub braked: f64,
}

impl Net {
    /// A DLG tested net: 379 N on seven of its threads, at 20.9 % (DLG test report 7116, 2021), its threads 25.4 mm apart. Its brake's stretch is an estimate.
    pub const KNITTED: Self =
        Self { breaks: NewtonsPerMeter::new(379.0 / (7.0 * 0.0254)), stretches: 0.209, braked: 0.02 };

    /// The pull of `layers` of it stretched by `strain`, over a metre's width, N/m; none once it has broken.
    #[must_use]
    pub fn pulls(&self, layers: f64, strain: f64) -> Option<f64> {
        (strain <= self.stretches).then(|| layers * self.breaks.value() * (strain / self.stretches).max(0.0))
    }
}

/// How much of what it pressed its rollers with the bale still pushes out with once the crop has relaxed: alfalfa's stress in a baler fell to 3 to 6 kPa
/// (Fang et al., *BioResources* 14(2):3860, 2019). And how far it springs out, over its radius, when nothing holds it (an estimate).
const RELAXES: f64 = 0.16;
const SPRINGS: f64 = 0.08;
/// The share of the work of flattening a bale's foot that it does not give back as it rolls on (an estimate for dry crop).
const LOSES: f64 = 0.3;

/// A bale.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Bale {
    /// Its mass.
    pub mass: Kilograms,
    /// Its radius, as it lies out of the chamber.
    pub radius: Meters,
    /// Its width.
    pub width: Meters,
    /// What it pushes its net out with.
    pub pressure: Pascals,
}

impl Bale {
    /// `mass` of `crop` pressed in `chamber`, let out in `layers` of `net`: it springs out until the net's pull `T` holds its pressure `p`, `T = p r`. None where nothing holds it, or the net
    /// breaks: it falls apart.
    #[must_use]
    pub fn out(chamber: &Chamber, crop: &Crop, mass: Kilograms, (net, layers): (&Net, f64)) -> Option<Self> {
        let pushes = |out: f64| RELAXES * chamber.pressure(crop, mass).value() * (1.0 - out / SPRINGS).max(0.0);
        let r = |out: f64| chamber.radius.value() * (1.0 + out);
        // Under half a turn there is no lap to hold the net's end.
        if layers < 1.5 {
            return None;
        }
        let (mut from, mut to) = (0.0, SPRINGS);
        for _ in 0..50 {
            let out = 0.5 * (from + to);
            if net.pulls(layers, net.braked + out)? < pushes(out) * r(out) { from = out } else { to = out }
        }
        Some(Self { mass, radius: Meters::new(r(to)), width: chamber.width, pressure: Pascals::new(pushes(to)) })
    }

    /// Half the length of its flat foot under `gravity`, m/s²: its weight over its pressure and its width.
    #[must_use]
    pub fn foot(&self, gravity: f64) -> Meters {
        let area = self.mass.value() * gravity / self.pressure.value().max(1.0);
        Meters::new((0.5 * area / self.width.value().max(1e-9)).min(self.radius.value()))
    }

    /// What holds it back as it rolls, over its weight, and so the steepest slope, by its tangent, that it stays on: the part of its foot's push that it does not give back stands ahead of its middle.
    #[must_use]
    pub fn rolling(&self, gravity: f64) -> f64 {
        LOSES * self.foot(gravity).value() / self.radius.value().max(1e-9)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A 231 kg bale of hay in three layers of net springs out by some 3 cm of its 60. By hand: the net's 12.2 kN/m a layer of strain against 4.6 kPa that falls to nothing at 8 %, `3 × 10.2 (ε + 0.02) = 2.76 (1 − 12.5 ε)(1 + ε)` in kN/m.
    /// Its foot is as wide as carries its weight, and it rolls off by itself on a slope of a few degrees, as makers warn. Of straw as light as it bales, or in one turn of net, it does not hold.
    #[test]
    fn a_bale_springs_out_until_its_net_holds_it_and_rolls_on_a_hill() {
        let (chamber, hay, net) = (Chamber::BALER, Crop::HAY, Net::KNITTED);
        let p = Pascals::new(28.7e3);
        let mass = chamber.full(&hay, p);
        let bale = Bale::out(&chamber, &hay, mass, (&net, 3.0)).unwrap();
        let out = bale.radius.value() / 0.6 - 1.0;
        let (layer, push) = (379.0 / (7.0 * 0.0254) / 0.209, 0.16 * 28.7e3 * 0.6);
        // `a ε² + b ε + c = 0` of the balance.
        let (a, b, c) = (12.5 * push, 3.0 * layer + 11.5 * push, 0.06 * layer - push);
        let hand = (-b + libm::sqrt(b * b - 4.0 * a * c)) / (2.0 * a);
        println!(
            "out {out:.4}, by hand {hand:.4}; {:.1} kPa, rolls on {:.1} degrees",
            1e-3 * bale.pressure.value(),
            libm::atan(bale.rolling(9.81)).to_degrees()
        );
        assert!((out - hand).abs() < 1e-4 && (0.02..0.06).contains(&out));
        assert!((3.0..15.0).contains(&libm::atan(bale.rolling(9.81)).to_degrees()));
        assert!(Bale::out(&chamber, &hay, mass, (&net, 1.0)).is_none());
        let more = Bale::out(&chamber, &hay, mass, (&net, 5.0)).unwrap();
        assert!(more.radius < bale.radius && more.pressure > bale.pressure);
    }
}
