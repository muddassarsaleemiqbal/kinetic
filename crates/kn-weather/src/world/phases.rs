//! Phases C and D over the grid (`weather.md` §6): each row the grid fills gives its ground a second of its weather and
//! lets its storms strike, so the ground follows the same slice-a-step cadence as the air. A skip steps the ground in
//! stretches of the driver's 600 s sub-steps, each under the grid filled at its end, and strikes nothing, as nobody
//! watched the time go by; the ground after a skip is close to the stepped one, not bit for bit.

use kn_units::{Meters, Seconds};
use kn_weather_lightning::{LightningStrikeEvent, Target};
use kn_weather_surface::Road;

use super::bursts::{Burst, Hailfall, burst};
use super::state::WeatherWorld;
use super::storms::{Scene, strikes};
use crate::ground::{Cover, Sky};

/// The longest stretch a skip steps the ground over: the driver's sub-step, s.
const STRETCH: f64 = 600.0;

/// 2⁵², where a double's last bit is worth one.
const TWO52: f64 = 4_503_599_627_370_496.0;

/// A whole number from 0 to 2⁵² as an integer, read from its bits; anything else gives 0.
pub(super) fn whole(value: f64) -> u64 {
    if !(0.0..TWO52).contains(&value) {
        return 0;
    }
    (value.floor() + TWO52).to_bits().saturating_sub(TWO52.to_bits())
}

/// A count as a double.
pub(super) fn real(count: usize) -> f64 {
    f64::from(u32::try_from(count).unwrap_or(u32::MAX))
}

/// What one pass over the grid's rows does.
pub(crate) struct Pass {
    /// The first row, and the row past the last.
    pub rows: (usize, usize),
    /// How long the ground stands under the weather.
    pub dt: Seconds,
    /// Whether the storms strike.
    pub strike: bool,
}

impl WeatherWorld {
    /// The sky over the map's centre at `time`.
    #[must_use]
    pub fn sky(&self, time: Seconds) -> Sky {
        let middle = Meters::new(real(self.grid.size()) * self.grid.spacing().value() / 2.0);
        self.light(time, middle, middle, Meters::new(0.0))
            .map_or_else(Sky::default, |light| Sky { sunlight: light.sunlight.global, longwave: light.longwave })
    }

    /// Phases C and D over a pass's rows, under the grid as it stands at `time`.
    pub(crate) fn ground_pass(&mut self, time: Seconds, pass: &Pass) {
        let sky = self.sky(time);
        let size = self.grid.size();
        let spacing = self.grid.spacing();
        let (seed, second) = (self.driver.settings().seed, whole(time.value()));
        let cells = self.grid.cells().iter().zip(self.grid.grounds()).zip(self.covers.iter_mut()).enumerate();
        for (index, ((weather, ground), cover)) in cells.skip(pass.rows.0.saturating_mul(size)) {
            if index >= pass.rows.1.saturating_mul(size) {
                break;
            }
            cover.step(weather, &sky, &self.road, pass.dt);
            if pass.strike {
                let east = (real(index % size.max(1)) + 0.5) * spacing.value();
                let north = (real(index / size.max(1)) + 0.5) * spacing.value();
                let scene = Scene {
                    seed,
                    second,
                    cell: u64::try_from(index).unwrap_or(0),
                    centre: (Meters::new(east), Meters::new(north)),
                    spacing,
                    targets: &self.targets,
                };
                self.bursts.extend(burst(weather, &scene, Seconds::new(pass.dt.value() * self.pace)));
                self.strikes.extend(strikes(weather, ground, &scene, Seconds::new(pass.dt.value() * self.pace)));
            }
        }
    }

    /// Skips to `time`: the driver, the grid and the ground in stretches of up to 600 s ending on the driver's
    /// sub-steps, the grid filled at the end of each with its rows over `threads`, and last of all at `time`.
    pub fn skip(&mut self, time: Seconds, threads: usize) {
        let mut at = self.covered.value();
        let rows = (0, self.grid.size());
        loop {
            let next = (((at / STRETCH).floor() + 1.0) * STRETCH).min(time.value());
            let end = Seconds::new(next);
            self.driver.advance_to(end);
            self.grid.evaluate(&self.driver, end, threads);
            if next > at {
                self.ground_pass(end, &Pass { rows, dt: Seconds::new(next - at), strike: false });
                self.drift(Seconds::new(next - at));
            }
            at = next;
            if at >= time.value() {
                break;
            }
        }
        self.tick = Seconds::new(time.value().floor());
        self.row = self.grid.size();
        self.covered = Seconds::new(at.max(self.covered.value()));
    }

    /// The hail falling at (`east`, `north`) at `now`, the heaviest shaft's over it.
    #[must_use]
    pub fn hail(&self, (east, north): (Meters, Meters), now: Seconds) -> Option<Hailfall> {
        let falls = self.bursts.iter().filter_map(|burst| burst.hails((east, north), now));
        falls.max_by(|a, b| a.rate.value().total_cmp(&b.rate.value()))
    }

    /// The downbursts blowing somewhere on the map, in the order they fell.
    #[must_use]
    pub fn bursts(&self) -> &[Burst] {
        &self.bursts
    }

    /// Lets `burst` fall, as a storm does its own: a lab's or a scenario's.
    pub fn let_fall(&mut self, burst: Burst) {
        self.bursts.push(burst);
    }

    /// The ground's cover in every cell, row by row from the south-west.
    #[must_use]
    pub fn covers(&self) -> &[Cover] {
        &self.covers
    }

    /// The road every cell's film drains as.
    pub fn set_road(&mut self, road: Road) {
        self.road = road;
    }

    /// The tall things lightning can strike.
    pub fn set_targets(&mut self, targets: Vec<Target>) {
        self.targets = targets;
    }

    /// Makes the storms' ground flashes come `pace` times as often (1 in play, never below 0): a lab's or a bench's
    /// accelerated storm (`weather.md` §5.1). Like the targets it is the game's to set again after a restore.
    pub fn set_storm_pace(&mut self, pace: f64) {
        self.pace = pace.max(0.0);
    }

    /// The strikes since the last call, oldest first.
    pub fn take_strikes(&mut self) -> Vec<LightningStrikeEvent> {
        core::mem::take(&mut self.strikes)
    }
}
