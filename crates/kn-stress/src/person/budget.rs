//! The person scenes and their budgets (`person.md` §5.1, §5.2).

/// A person scene's budget: per 60 fps frame at ×1, the scaling targets, and its peak person memory
/// (`person.md` §5.2).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PersonBudget {
    /// The person crates' average at ×1, ms.
    pub average: f64,
    /// The person crates' worst frame at ×1, ms.
    pub worst: f64,
    /// The whole simulation's average and worst frame at ×1 (physics, networks and terrain included), ms.
    pub total: [f64; 2],
    /// The person crates' averages allowed at ×2, ×4 and ×8, ms.
    pub scaled: [f64; 3],
    /// The most `average(×8) / average(×1)` may be.
    pub ratio: f64,
    /// The peak person memory at ×1, MB.
    pub memory: f64,
}

/// The person scenes.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum PersonKind {
    /// P1: 100 full bodies walking a rough construction site: mud, snow, ramps, stairs, carrying crates.
    Site,
    /// P2: 20 workers on moving ground: braking truck beds, swaying crane walkways, boat decks, ladders.
    Platforms,
    /// P3: 25 full and 75 reduced bodies among 1,000 kinematic and 10,000 statistical townspeople, the camera moving.
    Crowd,
    /// P4: 50 seated operators in cabs on braking vehicles, belted, a hand on the steering wheel.
    Cabs,
    /// P5: everything at once: site workers, riders, operators and waders with the crowd.
    Everything,
    /// P1 as it is played, someone standing in its middle: only the nearest are whole ([`super::PLAYED`]).
    SitePlayed,
    /// P2 as it is played, someone standing among its decks.
    PlatformsPlayed,
    /// P5 as it is played, someone standing among its workers.
    EverythingPlayed,
}

impl PersonKind {
    /// Every scene, in the design's order.
    pub const ALL: [Self; 5] = [Self::Site, Self::Platforms, Self::Crowd, Self::Cabs, Self::Everything];
    /// The scenes with every worker whole, and those as they are played.
    pub const EVERY: [Self; 8] = [
        Self::Site,
        Self::Platforms,
        Self::Crowd,
        Self::Cabs,
        Self::Everything,
        Self::SitePlayed,
        Self::PlatformsPlayed,
        Self::EverythingPlayed,
    ];

    /// The scene of which this is the one as it is played, or itself.
    #[must_use]
    pub const fn whole(self) -> Self {
        match self {
            Self::SitePlayed => Self::Site,
            Self::PlatformsPlayed => Self::Platforms,
            Self::EverythingPlayed => Self::Everything,
            other => other,
        }
    }

    /// Its short name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Site => "P1-site",
            Self::Platforms => "P2-platforms",
            Self::Crowd => "P3-crowd",
            Self::Cabs => "P4-cabs",
            Self::Everything => "P5-everything",
            Self::SitePlayed => "P1-played",
            Self::PlatformsPlayed => "P2-played",
            Self::EverythingPlayed => "P5-played",
        }
    }

    /// A scene by its short name, its number or its word (`p1`, `site`, `P1-site`).
    #[must_use]
    pub fn by_name(name: &str) -> Option<Self> {
        let lower = name.to_ascii_lowercase();
        Self::EVERY.into_iter().find(|k| {
            let n = k.name().to_ascii_lowercase();
            n == lower || n.split('-').any(|part| part == lower)
        })
    }

    /// Its budget (`person.md` §5.2's table).
    #[must_use]
    pub const fn budget(self) -> PersonBudget {
        match self.whole() {
            Self::Site | Self::SitePlayed => PersonBudget {
                average: 1.4,
                worst: 2.4,
                total: [5.2, 8.5],
                scaled: [2.9, 5.9, 12.0],
                ratio: 8.6,
                memory: 12.0,
            },
            Self::Platforms | Self::PlatformsPlayed => PersonBudget {
                average: 0.5,
                worst: 1.0,
                total: [3.5, 6.5],
                scaled: [1.0, 2.1, 4.3],
                ratio: 8.6,
                memory: 10.0,
            },
            Self::Crowd => PersonBudget {
                average: 0.9,
                worst: 1.8,
                total: [3.0, 5.5],
                scaled: [1.9, 3.9, 7.9],
                ratio: 8.8,
                memory: 14.0,
            },
            Self::Cabs => PersonBudget {
                average: 1.0,
                worst: 1.8,
                total: [4.8, 8.0],
                scaled: [2.1, 4.3, 8.7],
                ratio: 8.7,
                memory: 11.0,
            },
            Self::Everything | Self::EverythingPlayed => PersonBudget {
                average: 2.0,
                worst: 3.5,
                total: [8.0, 12.0],
                scaled: [4.1, 8.4, 17.2],
                ratio: 8.6,
                memory: 18.0,
            },
        }
    }

    /// The scene's worst frame for the whole simulation that may never be passed, ms: a 60 fps frame
    /// (`person.md` §5.2, P5: "no frame > 16.7 ms").
    #[must_use]
    pub const fn frame_limit(self) -> f64 {
        16.7
    }
}

#[cfg(test)]
mod tests {
    use super::PersonKind;

    /// A scene is found by its whole name, its number and its word.
    #[test]
    fn names() {
        for k in PersonKind::EVERY {
            assert_eq!(PersonKind::by_name(k.name()), Some(k));
        }
        assert_eq!(PersonKind::by_name("p3"), Some(PersonKind::Crowd));
        assert_eq!(PersonKind::by_name("cabs"), Some(PersonKind::Cabs));
        assert_eq!(PersonKind::by_name("p9"), None);
    }
}
