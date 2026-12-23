//! A hillside whose soil slides off the firm ground under it once rain has filled it (`terrain.md` §3.10).
//!
//! - **Whether it holds** is the infinite slope's balance (A. W. Skempton and F. A. DeLory, *Stability of natural slopes in London Clay*, 1957; Das, *Principles of Geotechnical
//!   Engineering*, §15.4 and 15.5): soil `z` deep on a slope `β`, with its water standing `m z` high on the firm ground and seeping down along it, is held by
//!   `(c + c_r) / (γ z sin β cos β) + (1 − m γ_w / γ) tan φ / tan β` times what drives it. `c_r` is what roots add: 1 to 20 kPa under trees, next to nothing once they are felled and
//!   rotted (T. H. Wu et al. 1979; R. C. Sidle 1991).
//! - **How high its water stands** is what the rain lets in against what seeps out at the foot: `n dh/dt = i − K h sin β / L`, whose steady end `i L / (K sin β)` is D. R.
//!   Montgomery and W. E. Dietrich's (Water Resources Research 30, 1994). So a gentle rain for days brings down what a short cloudburst runs off.

use kn_units::{Meters, MetersPerSecond, Pascals, PascalsPerMeter, Radians, Seconds};

/// Water's weight, N/m³.
const WATER: f64 = 9_806.65;

/// Soil on a firm slope.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Hillside {
    /// How steep it is.
    pub slope: Radians,
    /// How deep the soil lies, measured upright.
    pub deep: Meters,
    /// How long the slope above its foot is, along the ground: what its rain seeps past.
    pub long: Meters,
    /// The soil's cohesion, and what roots add to it.
    pub cohesion: Pascals,
    /// That.
    pub roots: Pascals,
    /// Its friction.
    pub friction: Radians,
    /// Its weight, wet.
    pub weight: PascalsPerMeter,
    /// How fast water runs through it, and the share of it that drains and fills.
    pub lets: MetersPerSecond,
    /// That share.
    pub pores: f64,
    /// How high water stands in it over the firm ground.
    pub water: Meters,
}

impl Hillside {
    /// How many times what drives it is what holds it: under 1 it goes.
    #[must_use]
    pub fn holds(&self) -> f64 {
        let (sin, cos) = (libm::sin(self.slope.value()), libm::cos(self.slope.value()));
        let (z, weight) = (self.deep.value(), self.weight.value());
        let drives = weight * z * sin * cos;
        if drives <= 0.0 {
            return f64::MAX;
        }
        let full = (self.water.value() / z).clamp(0.0, 1.0);
        let grips = (1.0 - full * WATER / weight) * weight * z * cos * cos * libm::tan(self.friction.value());
        (self.cohesion.value() + self.roots.value() + grips) / drives
    }

    /// `dt` of `rain`, of which it takes what it can: what runs off it.
    pub fn rains(&mut self, rain: MetersPerSecond, dt: Seconds) -> MetersPerSecond {
        let enters = f64::min(rain.value(), self.lets.value());
        let drains = self.lets.value() * libm::sin(self.slope.value()) / self.long.value();
        // Towards its steady end, exactly.
        let ends = if drains > 0.0 { enters / drains } else { self.deep.value() };
        let share = libm::exp(-drains * dt.value() / self.pores);
        let water = ends + (self.water.value() - ends) * share;
        self.water = Meters::new(water.clamp(0.0, self.deep.value()));
        MetersPerSecond::new(if water >= self.deep.value() { rain.value() } else { rain.value() - enters })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DAY: Seconds = Seconds::new(86_400.0);

    fn hill() -> Hillside {
        Hillside {
            slope: Radians::new(30.0_f64.to_radians()),
            deep: Meters::new(1.5),
            long: Meters::new(60.0),
            cohesion: Pascals::new(2_000.0),
            roots: Pascals::new(0.0),
            friction: Radians::new(33.0_f64.to_radians()),
            weight: PascalsPerMeter::new(18_000.0),
            lets: MetersPerSecond::new(5e-5),
            pores: 0.2,
            water: Meters::new(0.0),
        }
    }

    /// By hand: dry it holds `2 / (18 · 1.5 · sin 30° cos 30°) + tan 33° / tan 30°` = 0.171 + 1.125 = 1.296 times over; full of water 0.171 + 0.455 · 1.125 = 0.683. With 5 kPa of roots
    /// it stands full, at 1.111.
    #[test]
    fn water_takes_its_grip_and_roots_give_it_back() {
        let mut hill = hill();
        assert!((hill.holds() - 1.296).abs() < 1e-3, "{}", hill.holds());
        hill.water = hill.deep;
        assert!((hill.holds() - 0.683).abs() < 1e-3, "{}", hill.holds());
        hill.roots = Pascals::new(5_000.0);
        assert!((hill.holds() - 1.111).abs() < 1e-3, "{}", hill.holds());
    }

    /// 40 mm a day fills it to `i L / (K sin β)` = 1.11 m, which brings it down on the second day of it; the same 80 mm in an hour's cloudburst does not, and it dries out again
    /// within weeks.
    #[test]
    fn days_of_rain_bring_down_what_a_cloudburst_does_not() {
        let gentle = MetersPerSecond::new(0.04 / 86_400.0);
        let mut slow = hill();
        let mut hours = 0;
        while slow.holds() > 1.0 && hours < 400 {
            slow.rains(gentle, Seconds::new(3_600.0));
            hours += 1;
        }
        let mut ends = hill();
        for _ in 0..200 {
            ends.rains(gentle, DAY);
        }
        println!("down after {hours} h with {:.2} m of water, ends at {:.3} m", slow.water.value(), ends.water.value());
        assert!((ends.water.value() - 0.04 / 86_400.0 * 60.0 / (5e-5 * 0.5)).abs() < 1e-6);
        let mut burst = hill();
        let runs = burst.rains(MetersPerSecond::new(0.08 / 3_600.0), Seconds::new(3_600.0));
        println!(
            "a cloudburst leaves {:.2} m and {:.1e} m/s running off, {:.2}",
            burst.water.value(),
            runs.value(),
            burst.holds()
        );
        assert!(burst.holds() > 1.0);
        burst.rains(MetersPerSecond::new(0.0), DAY * 60.0);
        assert!(burst.water.value() < 0.05);
    }
}
