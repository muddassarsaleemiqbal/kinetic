//! One citizen's plan, and a population's from a seed.

use kn_math::DVec3;
use kn_units::Meters;

use super::{Route, Schedule};

/// Everything that fixes where a citizen is at any time: which route, its schedule, which side of the way, and
/// the stature their gait scales with.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Plan {
    /// The route's index in the crowd's routes.
    pub route: usize,
    /// The schedule along it.
    pub schedule: Schedule,
    /// How far to the left of the route's centre line they keep, m (negative: right).
    pub side: f64,
    /// Their stature.
    pub stature: Meters,
}

impl Plan {
    /// The scheduled point (ground plane, y zero) and velocity at time `t` on `route`.
    #[must_use]
    pub fn at(&self, route: &Route, t: f64) -> (DVec3, DVec3) {
        let m = self.schedule.at(t, route.length());
        let (p, tangent) = route.at(m.s);
        let left = DVec3::new(tangent.z, 0.0, -tangent.x);
        (p + left * self.side, tangent * m.rate)
    }
}

/// SplitMix64 (Steele, Lea & Flood, "Fast splittable pseudorandom number generators", OOPSLA 2014): the next state
/// and a uniform number in [0, 1).
fn next(state: &mut u64) -> f64 {
    *state = state.wrapping_add(0x9e37_79b9_7f4a_7c15);
    let mut z = *state;
    z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    z ^= z >> 31;
    f64::from(u32::try_from(z >> 40).unwrap_or(0)) / 16_777_216.0
}

/// `count` plans over `routes` routes from `seed`: each on a route by turn, walking 1.1–1.5 m/s, a dwell of 0–60 s at
/// the far end, a cycle of out and back plus 0–120 s, spread through it, keeping 0.2–1.0 m to either side, of a
/// stature between the 5th and 95th percentile (1.53–1.88 m). The ranges are estimates (`docs/decisions.md` §464):
/// the town's real timetables are the world's, later.
#[must_use]
pub fn scatter(seed: u64, count: usize, routes: &[Route]) -> Vec<Plan> {
    let mut state = seed;
    (0..count)
        .map(|i| {
            let route = if routes.is_empty() { 0 } else { i % routes.len() };
            let length = routes.get(route).map_or(1.0, Route::length);
            let speed = 1.1 + 0.4 * next(&mut state);
            let away = 60.0 * next(&mut state);
            let period = 2.0 * length / speed + away + 120.0 * next(&mut state);
            let offset = period * next(&mut state);
            let side = (0.2 + 0.8 * next(&mut state)) * if next(&mut state) < 0.5 { -1.0 } else { 1.0 };
            let stature = Meters::new(1.53 + 0.35 * next(&mut state));
            Plan { route, schedule: Schedule { speed, away, period, offset }, side, stature }
        })
        .collect()
}
