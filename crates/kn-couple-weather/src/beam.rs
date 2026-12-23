//! How far a driver sees by the headlamps at night, and the glare that fog and snow throw back out of the beam (`weather-precip.md` §4; Koschmieder's
//! law, as [`kn_weather_synoptic::visibility`] has it by day).
//!
//! Each metre of air that the beam lights scatters a little of it back to the eye. That light lies like a veil over whatever stands behind it: a thing `d` off is lit through `d` of the air and seen through `d`
//! more, so it fades as `e^(−2 σ d) / d²`, and the veil does not. The eye finds it while it stands out of the veil by an eighth of that and by the least
//! a driver's eye picks out at night. So a driver on full beam in fog looks into a white wall. A dipped beam is cut off flat under the horizon: the line of sight from the eyes, half a metre
//! over the lamps, runs above the lit air until far ahead, and the veil is thin.
//!
//! Beams are given by what a lamp sends toward each height over the road: the figures are UN Regulation 112's (class B, at 25 m: a dipped beam no more
//! than 0.7 lx above its cut-off, 1 % down, and 10 lx and more under it; a full beam 48 lx and more at its middle).

use kn_math::det;
use kn_units::{Meters, PerMeter};
use kn_weather_synoptic::visibility::THRESHOLD;

/// Lux at 25 m as candela.
const AT_25: f64 = 625.0;
/// What each lamp sends, cd: the full beam's middle, its half-width at a half, rad; the dipped beam's under its cut-off, falling off with the angle below it by that much, rad, and what
/// strays above.
const FULL: (f64, f64) = (70.0 * AT_25, 0.045);
const DIPPED: (f64, f64, f64) = (24.0 * AT_25, 0.06, 0.4 * AT_25);
/// The cut-off's fall, and how soft it is, rad.
const CUT: (f64, f64) = (0.01, 0.002);
/// How high the lamps and the driver's eyes are, and the middle of what is looked for (someone's legs), m; how dark that is.
const LAMPS: f64 = 0.7;
const EYES: f64 = 1.3;
const LEGS: f64 = 0.45;
const DARK: f64 = 0.10;
/// The share of the light scattered out of the beam that comes back, for each steradian, in the mean from 173° round to 180°, all that eyes just over the lamps get past the first 5 m: a cloud's droplets give `1/18.8` straight back
/// (O'Connor, Illingworth and Hogan, *J. Atmos. Oceanic Technol.* 21, 2004) and a fifth of that at 170° (Deirmendjian's cloud C1, 1969).
const BACK: f64 = 0.02;
/// The contrast that a driver's eye needs over the veil, two and a half times Koschmieder's twentieth, which is for someone who knows where to look; and the least it picks out in the dark, cd/m²
/// (estimates).
const CONTRAST: f64 = 0.12;
const LEAST: f64 = 0.03;
/// The step along the line of sight, as a share of how far out it is; where it starts, just ahead of the bonnet, and the farthest looked, m.
const STEP: f64 = 0.04;
const NEAR: f64 = 1.5;
const FAR: f64 = 400.0;

/// Which beam is on.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Beam {
    /// The full beam.
    Full,
    /// The dipped one.
    Dipped,
}

/// What a driver sees by a beam.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Sight {
    /// How far off someone in dark clothes on the road is found.
    pub far: Meters,
    /// The veil of scattered light that they are looked for through, cd/m².
    pub veil: f64,
}

impl Beam {
    /// What one lamp sends `down` below the horizon, rad, cd.
    fn sends(self, down: f64) -> f64 {
        match self {
            Self::Full => {
                let (most, half) = FULL;
                most * det::exp(-core::f64::consts::LN_2 * (down / half) * (down / half))
            }
            Self::Dipped => {
                let ((most, fades, strays), (cut, soft)) = (DIPPED, CUT);
                let under = 0.5 + 0.5 * det::tanh((down - cut) / soft);
                strays + under * most * det::exp(-(down - cut).max(0.0) / fades)
            }
        }
    }

    /// What a driver sees by two such lamps, whose lenses let `throws` of the beam go where it is aimed, in air of this `extinction` on a dark night.
    #[must_use]
    pub fn shows(self, extinction: PerMeter, throws: f64) -> Sight {
        let thick = extinction.value().max(0.0);
        let lamps = 2.0 * throws.clamp(0.0, 1.0);
        let at = |far: f64, high: f64| lamps * self.sends((LAMPS - high) / far) / (far * far) * det::exp(-thick * far);
        // The veil along a line of sight to the legs of someone `far` off, up to them and on past them.
        let veil = |far: f64| {
            let (mut s, mut sum) = (NEAR, 0.0);
            while s < FAR && thick * s < 12.0 {
                let ds = STEP * s;
                let middle = s + 0.5 * ds;
                let high = (EYES + (LEGS - EYES) * middle / far).max(0.0);
                if high > 0.0 {
                    sum += at(middle, high) * BACK * thick * det::exp(-thick * middle) * ds;
                }
                s += ds;
            }
            sum
        };
        let mut best = Sight { far: Meters::new(0.0), veil: veil(NEAR) };
        let mut far = NEAR;
        while far < FAR {
            let (shines, veiled) = (DARK / core::f64::consts::PI * at(far, LEGS) * det::exp(-thick * far), veil(far));
            if shines < CONTRAST * veiled + LEAST {
                break;
            }
            best = Sight { far: Meters::new(far), veil: veiled };
            far *= 1.0 + STEP;
        }
        best
    }

    /// The beam by which one sees farther where one can see `visibility` by day, and what each shows, the full one's first.
    #[must_use]
    pub fn best(visibility: Meters, throws: f64) -> (Self, [Sight; 2]) {
        let extinction = PerMeter::new(THRESHOLD / visibility.value().max(1.0));
        let shows = [Self::Full, Self::Dipped].map(|beam| beam.shows(extinction, throws));
        let [full, dipped] = shows;
        (if dipped.far.value() > full.far.value() { Self::Dipped } else { Self::Full }, shows)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// In clear air the full beam shows someone many times as far off as the dipped one; in fog that lets one see 40 m by day the dipped one shows them no less far, through
    /// a veil a tenth as bright. By hand a full beam in clear air: 2 × 43,750 cd × 0.1 / π / 0.03 = 304² m², dimmed a little for being aimed over their legs.
    #[test]
    fn full_beam_blinds_its_own_driver_in_fog() {
        for visibility in [60_000.0, 1_000.0, 200.0, 100.0, 60.0, 50.0, 40.0, 30.0] {
            println!("{visibility} m: {:?}", Beam::best(Meters::new(visibility), 1.0));
        }
        let (clear, [full, dipped]) = Beam::best(Meters::new(60_000.0), 1.0);
        assert!(clear == Beam::Full && full.far.value() > 2.0 * dipped.far.value(), "{full:?} {dipped:?}");
        assert!((250.0..304.0).contains(&full.far.value()), "{full:?}");
        let (fog, [full, dipped]) = Beam::best(Meters::new(40.0), 1.0);
        println!("{fog:?}");
        assert!(fog == Beam::Dipped && dipped.veil < 0.2 * full.veil, "{full:?} {dipped:?}");
        // Half the beam lost on an iced lens shows less in clear air; in fog the veil is halved with it, and it shows as far.
        let [bright, iced] = [1.0, 0.5].map(|throws| Beam::best(Meters::new(60_000.0), throws).1[0].far.value());
        assert!(iced < 0.8 * bright, "{iced} {bright}");
    }
}
