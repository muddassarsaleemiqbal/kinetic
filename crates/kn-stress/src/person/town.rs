//! The crowd's town: the routes of P3's and P5's townspeople and citizens, and of P3's site workers about the
//! camera, and the policies that put them at their levels.

use kn_math::{DVec3, det};
use kn_person::crowd::routes::scatter;
use kn_person::crowd::{Crowd, LodPolicy, Route};

/// P3's levels: the design's bands, with the nearest 25 full (P3's 25 at LOD0) instead of 6.
pub const ACTIVE: LodPolicy = LodPolicy { full_count: 25, ..LodPolicy::DESIGN };
/// P5's levels: no one embodied (P5's crowd is 1,000 kinematic and 10,000 statistical), the kinematic band the
/// design's.
pub const DISTANT: LodPolicy = LodPolicy { full: -100.0, reduced: -100.0, ..LodPolicy::DESIGN };

/// A ring of `radius` about `centre`, 48 sides.
fn ring(centre: DVec3, radius: f64) -> Option<Route> {
    let pts: Vec<DVec3> = (0..=48_u32)
        .map(|j| {
            let a = core::f64::consts::TAU * f64::from(j) / 48.0;
            centre + DVec3::new(radius * det::cos(a), 0.0, radius * det::sin(a))
        })
        .collect();
    Route::new(&pts)
}

/// The routes: `site` rings of 10–40 m about `centre` (the site's walkways), six rings of 120–320 m (the town's
/// streets) and 200 straight streets 0.5–5 km out; and how many of each there are.
fn routes(centre: DVec3, site: u32) -> (Vec<Route>, [usize; 2]) {
    let mut out = Vec::new();
    for k in 0..site {
        out.extend(ring(centre, 10.0 + 30.0 * f64::from(k) / f64::from(site.max(1))));
    }
    let walkways = out.len();
    for k in 0..6_u32 {
        out.extend(ring(centre, 120.0 + 40.0 * f64::from(k)));
    }
    let streets = out.len() - walkways;
    for k in 0..200_u32 {
        let a = core::f64::consts::TAU * f64::from(k) / 200.0;
        let r = 500.0 + 4_500.0 * f64::from(k % 10) / 10.0;
        let c = centre + DVec3::new(r * det::cos(a), 0.0, r * det::sin(a));
        let along = DVec3::new(-det::sin(a), 0.0, det::cos(a)) * 400.0;
        out.extend(Route::new(&[c - along, c + along]));
    }
    (out, [walkways, streets])
}

/// A crowd about `centre` at scale `k`: `workers` site workers on the walkways, 1,000 townspeople on the streets and
/// 10,000 citizens beyond, each `k` times, at the levels `policy` gives.
#[must_use]
pub fn crowd(centre: DVec3, k: u32, workers: u32, policy: LodPolicy) -> Crowd {
    let site = if workers > 0 { 8 } else { 0 };
    let (routes, [walkways, streets]) = routes(centre, site);
    let n = |x: u32| usize::try_from(x.saturating_mul(k)).unwrap_or(0);
    let mut plans = Vec::new();
    let mut add = |seed: u64, count: usize, from: usize, to: usize| {
        let mut p = scatter(seed, count, routes.get(from..to).unwrap_or(&[]));
        for plan in &mut p {
            plan.route += from;
        }
        plans.append(&mut p);
    };
    add(0x5EED, n(workers), 0, walkways);
    add(0x5EED ^ 1, n(1_000), walkways, walkways + streets);
    add(0x5EED ^ 2, n(10_000), walkways + streets, routes.len());
    Crowd::new(routes, &plans, policy)
}
