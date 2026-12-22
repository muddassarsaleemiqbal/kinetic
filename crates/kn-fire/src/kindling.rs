//! What starts a fire in dry grass without a flame: a live wire's arc where it lies on the ground, and a hot exhaust that stands in it.
//!
//! - **An arc** lights it within a tenth of a second, sooner the more current runs to earth. In the powerline trials of the State of Victoria (T. Marxsen, as shown to the Powerline
//!   Bushfire Safety Committee, 5 December 2016) grass under a fallen 22 kV wire was alight after 125 ms at 4 A, 50 to 60 ms at 50 A and 40 to 50 ms at 200 A. Between and past those
//!   this follows the straight line through them on logarithmic scales; under half an ampere, where the State sets its wires' protection to act, nothing is taken to light.
//! - **A hot surface** takes longer the nearer it is to 300 °C: ten minutes there, three minutes at 400 °C and a few seconds, here 5, at 500 °C (SAE 2017-01-1354, *Vehicle Fires
//!   Resulting from Hot Surface Ignition of Grass and Leaves*); under 290 °C no grass lit on W. M. Pitts's heated plates (NIST TN 1481, 2007).
//! - **Wetter grass** takes longer by as much as it takes more heat to dry and warm (Rothermel's heat of preignition), those trials' grass being taken as 5 % water.

use kn_math::det;
use kn_units::{Amps, Kelvin, Seconds};

/// How long an arc of so many amperes takes.
const ARCS: [[f64; 2]; 3] = [[4.0, 0.125], [50.0, 0.055], [200.0, 0.045]];
/// The least that lights anything, A.
const LEAST: f64 = 0.5;
/// How long a surface at so many degrees Celsius takes, s, and the coolest that lights anything.
const TOUCHES: [[f64; 2]; 3] = [[300.0, 600.0], [400.0, 180.0], [500.0, 5.0]];
const COOLEST: f64 = 290.0;
/// The water in the trials' grass, and what drying and lighting it take, kJ/kg (Rothermel's 250 and 1,116 Btu/lb).
const TRIED: f64 = 0.05;
const LIGHTS: [f64; 2] = [581.0, 2_596.0];
/// How fast what was warmed cools again once nothing warms it, 1/s (estimate: a blade does within seconds).
const COOLS: f64 = 0.2;

/// A place in the grass with something hot in it, and how far that has come to lighting it.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Kindling {
    /// The share of the time it takes that has gone.
    done: f64,
}

/// The value between the points of a `table` at `x`, both given as they are: `y` runs straight on logarithmic scales over what `of` makes of `x`, and on past the ends as their last stretch does.
fn along(table: &[[f64; 2]; 3], x: f64, of: impl Fn(f64) -> f64) -> f64 {
    let [first, middle, last] = *table;
    let (from, to) = if x < middle[0] { (first, middle) } else { (middle, last) };
    let share = (of(x) - of(from[0])) / (of(to[0]) - of(from[0]));
    det::exp(det::ln(from[1]) + share * det::ln(to[1] / from[1]))
}

/// How much longer grass with `moisture` of its dry weight in water takes than what was tried.
fn wetter(moisture: f64) -> f64 {
    let [dry, water] = LIGHTS;
    (dry + water * det::max(moisture, 0.0)) / (dry + water * TRIED)
}

impl Kindling {
    /// How long an arc that takes `current` to earth has to burn on grass with `moisture`; none where no time is long enough.
    #[must_use]
    pub fn arc_takes(current: Amps, moisture: f64) -> Option<Seconds> {
        let i = current.value();
        (i >= LEAST).then(|| Seconds::new(along(&ARCS, i, det::ln) * wetter(moisture)))
    }

    /// How long a `surface` has to lie in grass with `moisture`; none where no time is long enough.
    #[must_use]
    pub fn touch_takes(surface: Kelvin, moisture: f64) -> Option<Seconds> {
        let t = surface.to_celsius();
        (t >= COOLEST).then(|| Seconds::new(along(&TOUCHES, t, |t| t) * wetter(moisture)))
    }

    /// `dt` of an arc or a touch that `takes` so long, or of neither: whether it lights now.
    pub fn step(&mut self, takes: Option<Seconds>, dt: Seconds) -> bool {
        match takes {
            Some(takes) => self.done += dt.value() / det::max(takes.value(), 1e-6),
            None => self.done *= det::exp(-COOLS * dt.value()),
        }
        let lights = self.done >= 1.0;
        if lights {
            self.done = 0.0;
        }
        lights
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The trials' own times come back, in between them it is in between, and what is wetter, weaker or cooler takes longer or for ever.
    #[test]
    fn it_takes_as_long_as_the_trials_found() {
        let arc = |a: f64| Kindling::arc_takes(Amps::new(a), TRIED).map(Seconds::value);
        let touch = |c: f64| Kindling::touch_takes(Kelvin::from_celsius(c).unwrap(), TRIED).map(Seconds::value);
        for ([x, y], got) in ARCS.iter().map(|p| (p, arc(p[0]))).chain(TOUCHES.iter().map(|p| (p, touch(p[0])))) {
            assert!((got.unwrap() / y - 1.0).abs() < 1e-9, "{x}: {got:?}");
        }
        println!("{:?} {:?} {:?} {:?}", arc(0.5), arc(12.0), touch(350.0), touch(600.0));
        assert!((0.055..0.125).contains(&arc(12.0).unwrap()) && (180.0..600.0).contains(&touch(350.0).unwrap()));
        assert!(arc(0.4).is_none() && touch(280.0).is_none());
        assert!(Kindling::arc_takes(Amps::new(4.0), 0.2).unwrap().value() > 0.125 * 1.5);
    }

    /// An arc the protection cuts after 40 ms does not light it, one that burns on does, and a while after the first it is as if that had never been.
    #[test]
    fn it_adds_up_and_it_cools() {
        let (dt, mut place) = (Seconds::new(0.01), Kindling::default());
        let on = Kindling::arc_takes(Amps::new(200.0), TRIED);
        assert!((0..4).all(|_| !place.step(on, dt)));
        assert!((0..3_000).all(|_| !place.step(None, dt)));
        assert!((0..4).all(|_| !place.step(on, dt)) && place.step(on, dt));
    }
}
