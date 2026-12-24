//! Where on the map what the weather reaches stands, for a drawing.

use kn_units::Meters;

use super::Storm;

/// What stands or goes somewhere on the map.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Reached {
    /// A site whose machines stay on it.
    Site,
    /// A machine that drives over the map.
    Driven,
    /// A vehicle parked in the open.
    Parked,
    /// One parked in a shed.
    Housed,
    /// The boats and helicopters offshore.
    Craft,
}

/// How near the place where a site's rain is read a machine is on that site, m.
const ON_SITE: f64 = 1_000.0;

impl Storm {
    /// What its weather reaches and where on the map it is (east, north), each with a number that stays its own. Machines on a site are one place
    /// there: they stand closer than a map can show.
    #[must_use]
    pub fn reaches(&self) -> Vec<(usize, Reached, (Meters, Meters))> {
        let mut out = Vec::new();
        if let Some(g) = &self.site {
            let near = |at: (Meters, Meters)| {
                let [east, north] = [at.0 - g.rain_at.0, at.1 - g.rain_at.1].map(Meters::value);
                kn_math::det::hypot(east, north) < ON_SITE
            };
            let places = (1..).zip(g.site.places().map(|(x, z)| g.feed.place(x, z)));
            out.extend(places.filter(|(_, at)| !near(*at)).map(|(n, at)| (n, Reached::Driven, at)));
            if out.len() < g.site.machines() {
                out.push((0, Reached::Site, g.rain_at));
            }
        }
        out.extend(self.offshore.iter().map(|o| (0, Reached::Craft, o.at())));
        let parked = self.parked.iter().flat_map(|p| p.places()).enumerate();
        out.extend(parked.map(|(n, (at, indoors))| (n, if indoors { Reached::Housed } else { Reached::Parked }, at)));
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::weather::WeatherKind;

    /// Every vehicle of W4 is on the map where it is parked, half of them in sheds, and W1's ten that cross the island are each
    /// where they are while its ninety pickups lap the middle.
    #[test]
    fn what_the_weather_reaches_is_on_the_map() {
        for (kind, what, count) in [(WeatherKind::Skip, Reached::Housed, 50), (WeatherKind::Front, Reached::Driven, 10)]
        {
            let storm = kind.build(1);
            let grid = storm.weather().grid();
            let width = f64::from(u32::try_from(grid.size()).unwrap()) * grid.spacing().value();
            let all = storm.reaches();
            let on = |v: Meters| (0.0..=width).contains(&v.value());
            assert!(all.iter().all(|(_, _, (e, n))| on(*e) && on(*n)), "{kind:?}");
            assert_eq!(all.iter().filter(|(_, k, _)| *k == what).count(), count, "{kind:?}: {:?}", all.last());
        }
    }
}
