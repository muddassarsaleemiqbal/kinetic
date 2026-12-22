//! How much a [`Reach`] carries, how deep it runs for it, and a flood's way down it (`air-water-hydro.md` §2.1,
//! `weather-precip.md` §1.2).
//!
//! **Over the banks** the section is divided at them (Chow 1959 §6-5, the divided channel): the channel's flow is
//! Manning's over its own wetted bed and banks, and each side's land carries, at every distance `y` out, the flow of
//! its own depth `h = h₀ − y s`. Added up to the water's edge that is `(3/8) h₀^(8/3) √S / (n s)`, `h₀` the water over
//! the bank and `s` the land's rise.
//!
//! **Down the reach** the water between two stations is a store: what comes in less what the lower station carries at
//! its depth fills it, `dV/dt = Q_in − Q(d)`, `V = A(d) L` (the kinematic wave by storage; Chow, Maidment & Mays 1988
//! §8.3 and §9.4). Each step is solved for the depth at its end, so no water is made or lost and any step is steady.

use kn_units::{CubicMetersPerSecond, Meters, Seconds, SquareMeters};

use super::river::{Reach, Station, law, manning};

/// Halvings of the depth sought: 60 m to under a tenth of a micrometre.
const HALVINGS: u32 = 30;
/// The deepest a reach is reckoned, m.
const DEEPEST: f64 = 60.0;

impl Reach {
    /// The channel's own mean speed where it is `width` wide and its water `depth` deep.
    pub(super) fn main_speed(&self, width: f64, depth: f64) -> f64 {
        match self.plain {
            Some(plain) if depth > plain.banks.value() && width > 0.0 => {
                law(width * depth / (width + 2.0 * plain.banks.value()), self.roughness, self.slope)
            }
            _ => manning(Meters::new(width), Meters::new(depth), self.roughness, self.slope),
        }
    }

    /// The water's depth over the banks where it is `depth` deep, and the land's rise and roughness.
    fn over(&self, depth: f64) -> Option<(f64, f64, f64)> {
        let plain = self.plain?;
        let over = depth - plain.banks.value();
        (over > 0.0).then(|| (over, plain.rise.max(1e-4), plain.roughness))
    }

    /// The section's area where the channel is `width` wide and its water `depth` deep.
    #[must_use]
    pub fn section(&self, width: Meters, depth: Meters) -> SquareMeters {
        let depth = depth.value().max(0.0);
        let land = self.over(depth).map_or(0.0, |(over, rise, _)| over * over / rise);
        SquareMeters::new(width.value() * depth + land)
    }

    /// What the reach carries at that depth, running evenly down its slope.
    #[must_use]
    pub fn carries(&self, width: Meters, depth: Meters) -> CubicMetersPerSecond {
        let deep = depth.value().max(0.0);
        let main = width.value() * deep * self.main_speed(width.value(), deep);
        // Both sides, each (3/8) h₀ · v(h₀) · h₀ / s.
        let land = self
            .over(deep)
            .map_or(0.0, |(over, rise, roughness)| 0.75 * over * over / rise * law(over, roughness, self.slope));
        CubicMetersPerSecond::new(main + land)
    }

    /// The depth at which `f` reaches `target`, `f` rising with depth.
    fn depth_where(f: impl Fn(Meters) -> f64, target: f64) -> Meters {
        let (mut low, mut high) = (0.0, DEEPEST);
        for _ in 0..HALVINGS {
            let middle = 0.5 * (low + high);
            if f(Meters::new(middle)) < target {
                low = middle;
            } else {
                high = middle;
            }
        }
        Meters::new(0.5 * (low + high))
    }

    /// The depth the reach runs at where it is `width` wide and carries `flow`.
    #[must_use]
    pub fn runs_at(&self, width: Meters, flow: CubicMetersPerSecond) -> Meters {
        Self::depth_where(|d| self.carries(width, d).value(), flow.value().max(0.0))
    }

    /// Sets every station's water to what a steady `flow` runs at.
    pub fn settle(&mut self, flow: CubicMetersPerSecond) {
        for n in 0..self.stations.len() {
            let Some(width) = self.stations.get(n).map(|s| s.width) else { continue };
            let depth = self.runs_at(width, flow);
            self.fill(n, depth);
        }
    }

    /// Station `n`'s water, `depth` deep.
    fn fill(&mut self, n: usize, depth: Meters) {
        if let Some(station) = self.stations.get_mut(n) {
            station.surface = station.bed + depth;
        }
    }

    /// `inflow` enters at the first station for `dt`: every station rises or falls as the water reaches it. Gives what
    /// left past the last, on average over the step.
    pub fn route(&mut self, inflow: CubicMetersPerSecond, dt: Seconds) -> CubicMetersPerSecond {
        let step = dt.value().max(0.0);
        let Some(first) = self.stations.first().copied() else { return inflow };
        let head = self.runs_at(first.width, inflow);
        self.fill(0, head);
        let mut coming = inflow.value().max(0.0);
        for n in 1..self.stations.len() {
            let (Some(up), Some(here)) = (self.stations.get(n - 1).copied(), self.stations.get(n).copied()) else {
                continue;
            };
            let length = apart(&up, &here);
            let held = self.section(here.width, here.surface - here.bed).value() * length;
            let depth = Self::depth_where(
                |d| self.section(here.width, d).value() * length + step * self.carries(here.width, d).value(),
                held + step * coming,
            );
            let holds = self.section(here.width, depth).value() * length;
            self.fill(n, depth);
            if step > 0.0 {
                coming = (coming + (held - holds) / step).max(0.0);
            }
        }
        CubicMetersPerSecond::new(coming)
    }

    /// The water in the reach below its first station, m³.
    #[must_use]
    pub fn volume(&self) -> f64 {
        let pairs = self.stations.windows(2);
        pairs
            .filter_map(|pair| pair.first().zip(pair.get(1)))
            .map(|(up, here)| self.section(here.width, here.surface - here.bed).value() * apart(up, here))
            .sum()
    }

    /// How wide the water lies at station `n`, over the land it floods too.
    #[must_use]
    pub fn wide(&self, n: usize) -> Option<Meters> {
        let station = self.stations.get(n)?;
        let depth = (station.surface - station.bed).value();
        let land = self.over(depth).map_or(0.0, |(over, rise, _)| 2.0 * over / rise);
        Some(station.width + Meters::new(land))
    }
}

/// The level distance between two stations, m.
fn apart(a: &Station, b: &Station) -> f64 {
    let ([ax, az], [bx, bz]) = (a.at, b.at);
    kn_math::det::hypot(bx - ax, bz - az)
}

#[cfg(test)]
mod tests;
