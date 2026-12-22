//! Bench 6's monster scenes C2 to C4 at their sizes, and what each shows.

use kn_math::DVec3;
use kn_physics::BodyId;
use kn_rail_network::Network;
use kn_stress::seen::Crawling;
use kn_stress::terrain::Site;
use kn_stress::traction::c2::Budget;
use kn_stress::traction::train::measure as train_measure;
use kn_stress::traction::{c2, dozer, excavator, plough, train};

use super::{Frame, View};
use crate::palette::Tone;

/// The excavators' lane from the dozers', m, and a trench's share of it at each size.
const ASIDE: (f64, f64) = (30.0, 12.0);

/// A scene's budget at one size, ms a frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Limits {
    /// The traction's average.
    pub(crate) average: f64,
    /// The traction's worst and the whole's average and worst, where the table sets them.
    pub(crate) whole: Option<(f64, f64, f64)>,
}

/// A monster scene.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Kind {
    /// C2, the dozer and the excavator.
    Crawlers,
    /// C3, the train.
    Train,
    /// C4, the tractors ploughing.
    Plough,
}

impl Kind {
    /// How many sizes each scene is built at.
    pub(crate) const STEPS: usize = 4;

    /// The next one round.
    pub(crate) const fn next(self) -> Self {
        match self {
            Self::Crawlers => Self::Train,
            Self::Train => Self::Plough,
            Self::Plough => Self::Crawlers,
        }
    }

    /// Its size at `step` of its sizes: 1, 2, 4 or 8 times the scene; or the train's 4, 10, 20 or 40 wagons.
    pub(crate) fn size(self, step: usize) -> u32 {
        let sizes = if self == Self::Train { [4, 10, 20, 40] } else { [1, 2, 4, 8] };
        sizes.get(step).copied().unwrap_or(1)
    }

    /// Its short name.
    pub(crate) const fn name(self) -> &'static str {
        match self {
            Self::Crawlers => "C2",
            Self::Train => "C3",
            Self::Plough => "C4",
        }
    }

    /// Its name at `step`.
    pub(crate) fn title(self, step: usize) -> String {
        let n = self.size(step);
        match self {
            Self::Crawlers => format!("C2 ×{n}: {n} dozer{0} pushing, {n} excavator{0} digging", plural(n)),
            Self::Train => format!("C3, two locomotives and {n} wagons through the yard"),
            Self::Plough => format!("C4 ×{n}: {} tractors ploughing", 4 * n),
        }
    }

    /// Its budget at `step` (`tyres-tracks-rail.md` §6.2), ms: the traction's average, and its worst and the whole's
    /// average and worst where the table sets them, at the scene's own size. `None` for a train short of the forty
    /// wagons its budget is for.
    pub(crate) fn budget(self, step: usize) -> Option<Limits> {
        let whole = |b: Budget| Limits { average: b.traction.0, whole: Some((b.traction.1, b.total.0, b.total.1)) };
        // §6.2's 2×, 4× and 8× columns, the same for C2 and C4.
        let scaled = [0.65, 1.3, 2.7];
        match (self, step) {
            (Self::Crawlers, 0) => Some(whole(c2::BUDGET)),
            (Self::Plough, 0) => Some(whole(plough::BUDGET)),
            (Self::Crawlers | Self::Plough, n) => scaled.get(n - 1).map(|b| Limits { average: *b, whole: None }),
            (Self::Train, n) => (n + 1 == Self::STEPS).then(|| {
                let b = train_measure::BUDGET;
                whole(Budget { traction: b.traction, total: b.total })
            }),
        }
    }

    /// Its sites' hashes after `frames` frames at `step`, on the pool's threads and on one.
    pub(crate) fn determinism(self, step: usize, frames: u32) -> Vec<(Option<u64>, Option<u64>)> {
        let k = self.size(step);
        match self {
            Self::Crawlers => c2::determinism(k, frames).to_vec(),
            Self::Train => vec![train_measure::determinism(k, frames)],
            Self::Plough => vec![plough::determinism(k, frames)],
        }
    }
}

const fn plural(n: u32) -> &'static str {
    if n == 1 { "" } else { "s" }
}

/// A scene on bench 6.
pub(crate) enum Monster {
    /// C2's two sites, the excavators laid aside by so far.
    Crawlers(Box<dozer::Scene>, Box<excavator::Scene>, DVec3),
    /// C3.
    Train(Box<train::Train>),
    /// C4.
    Plough(Box<plough::Scene>),
}

impl Monster {
    /// `kind` at `step` of its sizes. `None` if it cannot be built.
    pub(crate) fn new(kind: Kind, step: usize) -> Option<Self> {
        let k = kind.size(step);
        Some(match kind {
            Kind::Crawlers => {
                let aside = DVec3::new(0.0, 0.0, -(ASIDE.0 + ASIDE.1 * f64::from(k)));
                Self::Crawlers(Box::new(dozer::Scene::new(k)?), Box::new(excavator::Scene::new(k)?), aside)
            }
            Kind::Train => Self::Train(Box::new(train::Train::new(k)?)),
            Kind::Plough => Self::Plough(Box::new(plough::Scene::new(k)?)),
        })
    }

    /// One 60 fps frame of four steps.
    pub(crate) fn frame(&mut self) -> Frame {
        match self {
            Self::Crawlers(dozers, diggers, _) => {
                let ((t0, r0), (t1, r1)) = (dozers.frame(), diggers.frame());
                Frame { traction: r0 + r1, total: t0 + t1 }
            }
            Self::Train(train) => {
                let s = train.frame();
                Frame { traction: s.traction, total: s.total }
            }
            Self::Plough(scene) => {
                let (total, traction) = scene.frame();
                Frame { traction, total }
            }
        }
    }

    /// Its worlds, to draw.
    pub(super) fn views(&self) -> Vec<View<'_>> {
        match self {
            Self::Crawlers(dozers, diggers, aside) => vec![
                View { world: &dozers.site.world, aside: DVec3::ZERO, soil: Some(dozers.site.terrain().world()) },
                View { world: &diggers.site.world, aside: *aside, soil: Some(diggers.site.terrain().world()) },
            ],
            Self::Train(train) => vec![View { world: train.world(), aside: DVec3::ZERO, soil: None }],
            Self::Plough(scene) => {
                vec![View { world: &scene.site.world, aside: DVec3::ZERO, soil: Some(scene.site.terrain().world()) }]
            }
        }
    }

    /// Its crawlers' tracks, each with its site's place among the views.
    pub(super) fn tracks(&self) -> Vec<(usize, Crawling)> {
        let of = |n: usize, site: &Site| -> Vec<(usize, Crawling)> {
            site.moving().tracks.into_iter().map(move |t| (n, t)).collect()
        };
        match self {
            Self::Crawlers(dozers, diggers, _) => [of(0, &dozers.site), of(1, &diggers.site)].concat(),
            Self::Train(_) | Self::Plough(_) => Vec::new(),
        }
    }

    /// The rails it runs on, to draw.
    pub(super) fn rails(&self) -> Option<&Network> {
        match self {
            Self::Train(train) => Some(train.network()),
            Self::Crawlers(..) | Self::Plough(_) => None,
        }
    }

    /// The bodies of it that are a train's wheelsets.
    pub(super) fn axles(&self) -> Vec<BodyId> {
        match self {
            Self::Train(train) => train.axles(),
            Self::Crawlers(..) | Self::Plough(_) => Vec::new(),
        }
    }

    /// The bodies of it that are on tyres, each with its tyre's radius and width.
    pub(super) fn wheels(&self) -> Vec<(BodyId, [f64; 2])> {
        match self {
            Self::Plough(scene) => scene.wheels(),
            Self::Crawlers(..) | Self::Train(_) => Vec::new(),
        }
    }

    /// Where its first machine is.
    pub(super) fn subject(&self) -> Option<DVec3> {
        match self {
            Self::Crawlers(dozers, ..) => dozers.readings().first().map(|r| r.at),
            Self::Train(train) => Some(train.front()),
            Self::Plough(scene) => scene.readings().first().map(|r| r.at),
        }
    }

    /// What its machines are doing, a line each.
    pub(crate) fn lines(&self) -> Vec<(String, Tone)> {
        match self {
            Self::Crawlers(dozers, diggers, _) => crawler_lines(dozers, diggers),
            Self::Train(train) => train_lines(train),
            Self::Plough(scene) => plough_lines(scene),
        }
    }
}

fn crawler_lines(dozers: &dozer::Scene, diggers: &excavator::Scene) -> Vec<(String, Tone)> {
    let mut out = Vec::new();
    if let Some(r) = dozers.readings().first() {
        let line = format!(
            "dozer: leg {}, blade pushing {:.0} kN, tracks {:.0} mm deep",
            r.leg,
            r.push / 1e3,
            r.sinkage * 1e3
        );
        out.push((line, Tone::Plain));
    }
    if let Some(s) = diggers.stands().first() {
        let most = s.loads.iter().copied().fold(0.0, f64::max);
        let least = s.loads.iter().copied().fold(f64::INFINITY, f64::min).min(most);
        let line = format!(
            "excavator: tilted {:.2}°, tracks {:.0} mm deep, road wheels {:.0} to {:.0} kN",
            s.tilt.to_degrees(),
            s.sinkage * 1e3,
            least / 1e3,
            most / 1e3
        );
        out.push((line, Tone::Plain));
    }
    out
}

fn train_lines(train: &train::Train) -> Vec<(String, Tone)> {
    let r = train.reading();
    let brakes = r.emergency.map_or_else(
        || "brakes released".to_owned(),
        |t| {
            format!(
                "emergency brakes on at {t:.1} s, cylinders {:.1} and {:.1} bar",
                r.cylinder.0 / 1e5,
                r.cylinder.1 / 1e5
            )
        },
    );
    let state = if r.fault {
        ("a row or the brake network failed".to_owned(), Tone::Bad)
    } else if r.broken {
        ("a knuckle has sheared".to_owned(), Tone::Bad)
    } else if !r.on_route {
        ("a wheelset has left the route".to_owned(), Tone::Bad)
    } else {
        ("every wheelset on its route, every knuckle whole".to_owned(), Tone::Good)
    };
    vec![
        (format!("{:.1} s: {:.1} km/h; {brakes}", r.time, r.speed * 3.6), Tone::Plain),
        (
            format!(
                "brake pipe {:.1} bar at the front, {:.1} at the rear; couplers {:.0} kN pull, {:.0} push at most",
                r.pipe.0 / 1e5,
                r.pipe.1 / 1e5,
                r.peak.0 / 1e3,
                -r.peak.1 / 1e3
            ),
            Tone::Plain,
        ),
        state,
    ]
}

fn plough_lines(scene: &plough::Scene) -> Vec<(String, Tone)> {
    let mut out = Vec::new();
    if let Some(r) = scene.readings().first() {
        let work = if r.working { "ploughing" } else { "turning, plough up" };
        out.push((format!("tractor 1 {work}: {:.2} m/s, draft {:.1} kN", r.speed, r.draft / 1e3), Tone::Plain));
        let each = |xs: &[f64], by: f64| xs.iter().map(|x| format!("{:.0}", x * by)).collect::<Vec<_>>().join(" ");
        out.push((format!("tyres (rear, front): load {} kN", each(&r.loads, 1e-3)), Tone::Plain));
        out.push((format!("  slip {} %, sinkage {} mm", each(&r.slip, 100.0), each(&r.sinkage, 1e3)), Tone::Plain));
    }
    out
}
