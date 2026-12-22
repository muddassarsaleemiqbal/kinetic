//! Fire that runs along the ground through grass, brush and litter: R. C. Rothermel's model (*A Mathematical Model for Predicting Fire Spread
//! in Wildland Fuels*, USDA INT-115, 1972, as set out by P. L. Andrews, RMRS-GTR-371, 2018), which fire services plan by.
//!
//! - **How fast** its front goes is the heat it throws ahead over the heat that brings the fuel there to light: `R = I_R ξ (1 + φ_w + φ_s) / (ρ_b
//!   ε Q)`. Wind and slope lean the flames over the fuel ahead; water in the fuel damps the fire and has to boil off first, and past the
//!   fuel's moisture of extinction nothing runs.
//! - **How tall** its flames stand follows from what a metre of front gives off, `L = 0.0775 I^0.46` in metres and kW/m (G. M. Byram 1959).
//! - **Its shape.** In a wind a fire lit at a point grows as an ellipse with that point at a focus, longer the stronger the wind (H. E. Anderson, USDA
//!   INT-305, 1983): its flanks and its back go slowly ([`Front::towards`]).
//! - **How wet dead grass is** follows the air within the hour (A. J. Simard 1968): [`Dead::settled`].
//! - **What stops it**: a strip with nothing to burn that is wider than its flames reach over, some 1.5 flame lengths ([`Front::jumps`], the rule of thumb of
//!   Byram's and Wilson's firebreak trials), and wetting.
//!
//! Its sums run over the sizes of what grows there (F. A. Albini, USDA INT-30, 1976): the fine dead stuff, dead sticks up to 25 mm and up to 76 mm thick, and green leaves, which
//! hold their own water and burn only where enough dead fuel under them does.

use kn_math::det;
use kn_units::{Kelvin, KilogramsPerSquareMeter, Meters, MetersPerSecond, Seconds, WattsPerSquareMeter};

/// Pounds a square foot, feet, and feet a minute in SI, and what a Btu and a Btu/(ft²·min) are.
const LOAD: f64 = 4.882_43;
const FOOT: f64 = 0.3048;
const FEET_A_MINUTE: f64 = FOOT / 60.0;
const FLUX: f64 = 1_055.06 / (FOOT * FOOT * 60.0);
/// Fuel's heat, Btu/lb, its particles' density, lb/ft³, and its minerals: all of them, and those that damp it (Rothermel's own).
const HEAT: f64 = 8_000.0;
const SOLID: f64 = 32.0;
const MINERALS: [f64; 2] = [0.0555, 0.010];
/// The least wind Anderson's ellipse is fitted for, and the longest it makes one.
const LONGEST: f64 = 8.0;
/// How many flame lengths a bare strip has to be wide to stop a front.
const STOPS: f64 = 1.5;

/// What burns on the ground.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Bed {
    /// Its fine dead fuel, dry.
    pub load: KilogramsPerSquareMeter,
    /// Its dead sticks, 6 to 25 mm thick and 25 to 76 mm.
    pub sticks: [KilogramsPerSquareMeter; 2],
    /// Its green leaves and shoots, dry.
    pub green: KilogramsPerSquareMeter,
    /// How deep it stands.
    pub depth: Meters,
    /// How fine its fine dead fuel is: its surface for its volume, 1/m.
    pub fine: f64,
    /// The water in it, as a share of its dry weight, at which nothing runs through it.
    pub damp: f64,
}

/// The surface for their volume of the two sizes of stick and of green leaves, 1/ft, and the water that leaves hold, a share of their dry weight, in full growth.
const STICKS: [f64; 2] = [109.0, 30.0];
const LEAVES: f64 = 1_500.0;
const GREEN: f64 = 1.0;
/// The kinds of fuel a bed is summed over: fine, two sizes of stick, green.
const KINDS: usize = 4;

impl Bed {
    /// Short grass, 0.3 m, dry: fuel model 1 of H. E. Anderson, *Aids to Determining Fuel Models*, USDA INT-122, 1982, whose loads these are.
    pub const SHORT_GRASS: Self = Self::of([0.74, 0.0, 0.0, 0.0], [1.0, 3_500.0, 0.12]);
    /// Grass under open timber: his model 2.
    pub const OPEN_WOOD: Self = Self::of([2.0, 1.0, 0.5, 0.5], [1.0, 3_000.0, 0.15]);
    /// Tall grass, 0.75 m: his model 3.
    pub const TALL_GRASS: Self = Self::of([3.01, 0.0, 0.0, 0.0], [2.5, 1_500.0, 0.25]);
    /// Brush 2 m high, much of it dead: his model 4.
    pub const TALL_BRUSH: Self = Self::of([5.01, 4.01, 2.0, 5.01], [6.0, 2_000.0, 0.2]);
    /// Young green brush: his model 5.
    pub const GREEN_BRUSH: Self = Self::of([1.0, 0.5, 0.0, 2.0], [2.0, 2_000.0, 0.2]);
    /// Dry brush, or the slash of hardwoods: his model 6.
    pub const DRY_BRUSH: Self = Self::of([1.5, 2.5, 2.0, 0.0], [2.5, 1_750.0, 0.25]);
    /// Needles under a closed conifer wood: his model 8.
    pub const NEEDLES: Self = Self::of([1.5, 1.0, 2.5, 0.0], [0.2, 2_000.0, 0.3]);
    /// Leaves under broadleaved trees in autumn: his model 9.
    pub const LEAF_LITTER: Self = Self::of([2.92, 0.41, 0.15, 0.0], [0.2, 2_500.0, 0.25]);
    /// Litter and undergrowth under old timber, with fallen wood: his model 10.
    pub const UNDERGROWTH: Self = Self::of([3.01, 2.0, 5.01, 2.0], [1.0, 2_000.0, 0.25]);
    /// What felling leaves lying, a middling lot: his model 12.
    pub const SLASH: Self = Self::of([4.01, 14.03, 16.53, 0.0], [2.3, 1_500.0, 0.2]);

    /// From loads, US tons an acre, a depth, ft, a surface for volume, 1/ft, and a moisture of extinction.
    const fn of([fine, small, large, green]: [f64; KINDS], [depth, surface, damp]: [f64; 3]) -> Self {
        const fn load(tons: f64) -> KilogramsPerSquareMeter {
            KilogramsPerSquareMeter::new(tons * 2_000.0 / 43_560.0 * LOAD)
        }
        Self {
            load: load(fine),
            sticks: [load(small), load(large)],
            green: load(green),
            depth: Meters::new(depth * FOOT),
            fine: surface / FOOT,
            damp,
        }
    }

    /// Everything that grows there, dry.
    #[must_use]
    pub fn all(&self) -> KilogramsPerSquareMeter {
        self.load + self.sticks[0] + self.sticks[1] + self.green
    }

    /// The share of the wind 10 m over open ground that blows at its flames' height: the mean over the flame of the wind's own profile over what
    /// stands there (F. A. Albini and R. G. Baughman, USDA INT-221, 1979), theirs being for the wind 20 ft over the grass, 1.15 times less.
    #[must_use]
    pub fn feels(&self) -> f64 {
        let deep = det::max(self.depth.value() / FOOT, 0.1);
        1.83 / det::ln((20.0 + 0.36 * deep) / (0.13 * deep)) / 1.15
    }
}

/// What a front is like where it runs fastest, and round the rest of its fire.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Front {
    /// How fast it goes with the wind or up the slope.
    pub speed: MetersPerSecond,
    /// The heat a square metre of its burning zone gives.
    pub flux: WattsPerSquareMeter,
    /// How long the fire stays at one place.
    pub stays: Seconds,
    /// The way it runs, `(x, z)`, a unit vector; nothing where neither wind nor slope drives it.
    pub way: [f64; 2],
    /// How many times as long as wide its fire grows.
    pub longer: f64,
}

/// The dead fuel's own weather.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Dead;

impl Dead {
    /// The share of its dry weight in water that fine dead fuel settles at in air at `air` of relative `humidity`, 0 to 1 (Simard 1968, in °F and percent).
    #[must_use]
    pub fn settled(air: Kelvin, humidity: f64) -> f64 {
        let (t, h) = (air.to_celsius() * 1.8 + 32.0, det::clamp(humidity, 0.0, 1.0) * 100.0);
        let percent = if h < 10.0 {
            0.032_29 + 0.281_073 * h - 0.000_578 * h * t
        } else if h < 50.0 {
            2.227_49 + 0.160_107 * h - 0.014_784 * t
        } else {
            21.060_6 + 0.005_565 * h * h - 0.000_35 * h * t - 0.483_199 * h
        };
        det::max(percent, 0.0) / 100.0
    }
}

/// `of` each pair of `a` and `b`.
fn pairs(a: [f64; KINDS], b: [f64; KINDS], of: impl Fn(f64, f64) -> f64) -> [f64; KINDS] {
    let mut out = [0.0; KINDS];
    for (out, (a, b)) in out.iter_mut().zip(a.into_iter().zip(b)) {
        *out = of(a, b);
    }
    out
}

/// How much of its heat fuel gives with a `share` of the water at which it gives none.
fn damps(share: f64) -> f64 {
    let wet = det::clamp(share, 0.0, 1.0);
    1.0 - 2.59 * wet + 5.11 * wet * wet - 3.52 * wet * wet * wet
}

impl Front {
    /// The front that runs through `bed` holding `moisture` of its dry weight in water, in a `wind` at the flames' own height, `(x, z)` m/s, up a
    /// slope that climbs `climbs`, `(x, z)` m a metre. None where it is too wet to run.
    #[must_use]
    pub fn new(bed: &Bed, moisture: f64, wind: [f64; 2], climbs: [f64; 2]) -> Option<Self> {
        let depth = bed.depth.value() / FOOT;
        // Its kinds: how much of each, lb/ft², and its surface for its volume, 1/ft.
        let loads = [bed.load, bed.sticks[0], bed.sticks[1], bed.green].map(|w| w.value() / LOAD);
        let surfaces = [bed.fine * FOOT, STICKS[0], STICKS[1], LEAVES];
        if loads[0] <= 0.0 || depth <= 0.0 || surfaces[0] <= 0.0 || moisture >= bed.damp {
            return None;
        }
        // How much each kind counts by its surface, within the dead and the green, and those two against one another.
        let areas = pairs(loads, surfaces, |w, s| w * s / SOLID);
        let ([dead, green], all) = ([areas[0] + areas[1] + areas[2], areas[3]], areas.iter().sum::<f64>());
        let counts = [areas[0] / dead, areas[1] / dead, areas[2] / dead];
        let halves = [dead / all, green / all];
        let fine = halves[0] * (counts[0] * surfaces[0] + counts[1] * surfaces[1] + counts[2] * surfaces[2])
            + halves[1] * LEAVES;
        // How closely it is packed, against how closely it burns best.
        let packed = loads.iter().sum::<f64>() / depth / SOLID;
        let best = 3.348 * det::pow(fine, -0.8189);
        let ratio = packed / best;
        let quick = det::pow(fine, 1.5);
        let a = 133.0 * det::pow(fine, -0.7913);
        let rate = quick / (495.0 + 0.0594 * quick) * det::pow(ratio, a) * det::exp(a * (1.0 - ratio));
        // The green burns by the heat of the dead under it: the wetter the most it may hold, the more dead fuel it stands in.
        let under = |k: usize, w: f64| w * det::exp(-138.0 / surfaces.get(k).copied().unwrap_or(1.0));
        let kindles: f64 = loads.iter().take(3).enumerate().map(|(k, w)| under(k, *w)).sum();
        let stands = loads[3] * det::exp(-500.0 / LEAVES);
        let lives = if stands > 0.0 {
            det::max(2.9 * kindles / stands * (1.0 - moisture / bed.damp) - 0.226, bed.damp)
        } else {
            1.0
        };
        let [all_ash, silica] = MINERALS;
        // Sticks of a size share the fine's bin only where they are as fine as it: here none is, so each dead kind's load counts by its own surface.
        let net = pairs([loads[0], loads[1], loads[2], 0.0], [counts[0], counts[1], counts[2], 0.0], |w, f| w * f)
            .iter()
            .sum::<f64>();
        let burns = |load: f64, water: f64, most: f64| load * (1.0 - all_ash) * HEAT * damps(water / most);
        let flux =
            rate * (burns(net, moisture, bed.damp) + burns(loads[3], GREEN, lives)) * 0.174 * det::pow(silica, -0.19);
        let ahead = det::exp((0.792 + 0.681 * det::sqrt(fine)) * (packed + 0.1)) / (192.0 + 0.2595 * fine);
        let warms = |k: usize, count: f64, water: f64| {
            count * det::exp(-138.0 / surfaces.get(k).copied().unwrap_or(1.0)) * (250.0 + 1_116.0 * water)
        };
        let dries: f64 = counts.iter().enumerate().map(|(k, c)| warms(k, *c, moisture)).sum();
        let lights = loads.iter().sum::<f64>() / depth * (halves[0] * dries + halves[1] * warms(3, 1.0, GREEN));
        let still = flux * ahead / lights;
        // The wind's push and the slope's, each along its own way, added as vectors.
        let blows = det::hypot(wind[0], wind[1]);
        let (b, c) = (0.025_26 * det::pow(fine, 0.54), 7.47 * det::exp(-0.133 * det::pow(fine, 0.55)));
        let e = 0.715 * det::exp(-3.59e-4 * fine);
        // No more wind than its own heat can lean into: Rothermel's limit.
        let feet = det::min(blows / FEET_A_MINUTE, 0.9 * flux);
        let by_wind = c * det::pow(feet, b) * det::pow(ratio, -e);
        let steep = det::hypot(climbs[0], climbs[1]);
        let by_slope = 5.275 * det::pow(packed, -0.3) * steep * steep;
        let along = |k: usize| {
            let part = |of: [f64; 2], size: f64, by: f64| {
                if size > 0.0 { of.get(k).copied().unwrap_or(0.0) / size * by } else { 0.0 }
            };
            part(wind, blows, by_wind) + part(climbs, steep, by_slope)
        };
        let push = [along(0), along(1)];
        let pushed = det::hypot(push[0], push[1]);
        let way = if pushed > 0.0 { push.map(|p| p / pushed) } else { [0.0; 2] };
        // The wind alone that would push it so, for its shape, mi/h.
        let like = det::pow(pushed / c * det::pow(ratio, e), 1.0 / b) * FEET_A_MINUTE * 2.236_94;
        let longer = 0.936 * det::exp(0.2566 * like) + 0.461 * det::exp(-0.1548 * like) - 0.397;
        Some(Self {
            speed: MetersPerSecond::new(still * (1.0 + pushed) * FEET_A_MINUTE),
            flux: WattsPerSquareMeter::new(flux * FLUX),
            stays: Seconds::new(384.0 / fine * 60.0),
            way,
            longer: det::clamp(longer, 1.0, LONGEST),
        })
    }

    /// How fast it goes along `(x, z)`, a unit vector: all its speed with its way, and least against it.
    #[must_use]
    pub fn towards(&self, along: [f64; 2]) -> MetersPerSecond {
        // An ellipse from its focus: `R (1 − e) / (1 − e cos θ)`.
        let square = self.longer * self.longer;
        let e = det::sqrt(det::max(square - 1.0, 0.0)) / self.longer;
        let cos = self.way[0] * along[0] + self.way[1] * along[1];
        self.speed * ((1.0 - e) / (1.0 - e * cos))
    }

    /// What a metre of its front gives off where that goes at `speed`, W/m: the heat of all that burns at a place, at the pace it passes.
    #[must_use]
    pub fn intensity(&self, speed: MetersPerSecond) -> f64 {
        self.flux.value() * self.stays.value() * speed.value()
    }

    /// How long its flames are where it goes at `speed`.
    #[must_use]
    pub fn flames(&self, speed: MetersPerSecond) -> Meters {
        Meters::new(0.0775 * det::pow(self.intensity(speed) * 1e-3, 0.46))
    }

    /// Whether it gets over a strip with nothing to burn that is `wide`, where it comes at `speed`.
    #[must_use]
    pub fn jumps(&self, wide: Meters, speed: MetersPerSecond) -> bool {
        self.flames(speed).value() * STOPS > wide.value()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Anderson's own figures for these beds in a wind of 5 miles an hour at the flames, 8 % of water in the dead and as much as its own weight in the green: the
    /// front's speed in chains an hour, of 5.59 mm/s, and its flames in feet.
    #[test]
    fn it_burns_as_fast_as_the_fire_services_tables() {
        for (bed, chains, feet) in [
            (Bed::SHORT_GRASS, 78.0, 4.0),
            (Bed::OPEN_WOOD, 35.0, 6.0),
            (Bed::TALL_GRASS, 104.0, 12.0),
            (Bed::TALL_BRUSH, 75.0, 19.0),
            (Bed::GREEN_BRUSH, 18.0, 4.0),
            (Bed::DRY_BRUSH, 32.0, 6.0),
            (Bed::NEEDLES, 1.6, 1.0),
            (Bed::LEAF_LITTER, 7.5, 2.6),
            (Bed::UNDERGROWTH, 7.9, 4.8),
            (Bed::SLASH, 13.0, 8.0),
        ] {
            let front = Front::new(&bed, 0.08, [2.2352, 0.0], [0.0; 2]).unwrap();
            let (goes, flames) = (front.speed.value() / 5.588e-3, front.flames(front.speed).value() / 0.3048);
            println!(
                "{goes:.1} chains an hour of {chains}, {flames:.1} ft of {feet}, {:.1} times as long as wide",
                front.longer
            );
            assert!((goes / chains - 1.0).abs() < 0.2 && (flames / feet - 1.0).abs() < 0.12, "{goes} {flames}");
        }
    }

    /// It climbs a hill faster and goes down it slowly; wet grass does not burn; and a strip its flames reach over does not stop it.
    #[test]
    fn slope_drives_it_and_water_stops_it() {
        let front = |water, climbs| Front::new(&Bed::TALL_GRASS, water, [0.0; 2], climbs);
        let (flat, hill) = (front(0.08, [0.0; 2]).unwrap(), front(0.08, [0.5, 0.0]).unwrap());
        assert!(hill.speed.value() > 3.0 * flat.speed.value() && hill.way == [1.0, 0.0]);
        assert!((hill.towards([1.0, 0.0]).value() - hill.speed.value()).abs() < 1e-12);
        assert!(hill.towards([-1.0, 0.0]).value() < 0.3 * hill.speed.value());
        assert!(front(0.26, [0.0; 2]).is_none() && front(0.2, [0.0; 2]).unwrap().speed.value() < flat.speed.value());
        let blown = Front::new(&Bed::TALL_GRASS, 0.08, [5.0, 0.0], [0.0; 2]).unwrap();
        println!("{:.2} m/s with flames of {:.1} m", blown.speed.value(), blown.flames(blown.speed).value());
        assert!(blown.jumps(Meters::new(4.0), blown.speed) && !blown.jumps(Meters::new(15.0), blown.speed));
    }

    /// Fine dead fuel at 21 °C settles at 5 % of its weight in air at a quarter of saturation, and near 20 % at nine tenths.
    #[test]
    fn dead_grass_follows_the_air() {
        let at = |h| Dead::settled(Kelvin::from_celsius(21.1).unwrap(), h);
        println!("{:.3} {:.3}", at(0.25), at(0.9));
        assert!((at(0.25) - 0.052).abs() < 0.002 && (0.18..0.22).contains(&at(0.9)) && at(0.05) < 0.02);
    }
}
