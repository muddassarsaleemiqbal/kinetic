//! What keeps a track on its idler and its sprocket (`tracks.md` §3.2, §6.1): the chain's tension from its grease
//! adjuster, the flanges it is held against, and the climb over them when the ground pushes an end sideways harder than
//! they hold. The analytic belt's tier; at full detail the links' own contact with the flanges decides it.
//!
//! After each step ([`Guides::step`]) each end of the run takes the ground's push across the shoes nearest it, the end
//! three as `tracks.md` §6.1 counts them, against Nadal's limit at the load the chain's runs press it down with
//! (`kn_track::detrack`), and climbs by as far as the end slides across the ground. Over the flange's height the track
//! is off: its sprocket drives nothing, and the chain lies wedged under the rollers, so that side drags until it is put
//! back ([`Guides::seat`]).

use kn_math::DVec3;
use kn_physics::World;
use kn_track::detrack::{Climb, Guide, held_on, wrap_load};
use kn_track::running::{Settled, Undercarriage, sag, spans};
use kn_units::{CubicMeters, Meters, MetersPerSecond, NewtonMeters, Newtons, Radians};

use super::Track;

/// The shoes at an end whose sideways push the end's flange takes.
const SHOES: f64 = 3.0;
/// The friction a wedged chain drags on the rollers with: dry steel on steel, 0.6 (Meriam & Kraige, *Statics*, 7th ed.,
/// 2012, Table D/1, static).
const WEDGED: f64 = 0.6;
/// Halvings of the grease when it is filled to a sag.
const HALVINGS: u32 = 60;

/// An end of a track's run.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum End {
    /// The idler, at the front.
    Idler,
    /// The sprocket, at the rear.
    Sprocket,
}

/// How an end stood over the last step.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Held {
    /// The ground's push across it.
    pub push: Newtons,
    /// The most its flange holds at its tension.
    pub most: Newtons,
    /// The share of the flange it has climbed: one is over it.
    pub climbed: f64,
}

/// A track's guides.
#[derive(Clone, Debug, PartialEq)]
pub struct Guides {
    gear: Undercarriage,
    guide: Guide,
    grease: f64,
    settled: Settled,
    /// The idler's and the sprocket's climbs, and how each stood.
    climbs: [Climb; 2],
    held: [Held; 2],
    off: Option<End>,
    thrust: f64,
}

impl Guides {
    /// The guides `guide` of running gear `gear`, its adjuster filled until the top run's longest span hangs `slack`
    /// (its sag). `None` where the chain does not fit.
    #[must_use]
    pub fn new(gear: Undercarriage, guide: Guide, slack: Meters) -> Option<Self> {
        let hangs = |grease: f64| gear.settle(CubicMeters::new(grease)).map(|s| hang(&gear, &s));
        let (mut low, mut high) = (0.0, gear.cylinder.value() * gear.recoil.stroke.value());
        // More grease draws the chain tighter, until it does not fit at all.
        for _ in 0..HALVINGS {
            let mid = 0.5 * (low + high);
            if hangs(mid).is_some_and(|h| h > slack) {
                low = mid;
            } else {
                high = mid;
            }
        }
        let settled = gear.settle(CubicMeters::new(low))?;
        Some(Self {
            gear,
            guide,
            grease: low,
            settled,
            climbs: [Climb::seated(); 2],
            held: [Held::default(); 2],
            off: None,
            thrust: 0.0,
        })
    }

    /// Lets `volume` of grease out of the adjuster (in, where negative), as far as the chain still fits.
    pub fn bleed(&mut self, volume: CubicMeters) {
        let grease = (self.grease - volume.value()).max(0.0);
        if let Some(settled) = self.gear.settle(CubicMeters::new(grease)) {
            self.grease = grease;
            self.settled = settled;
        }
    }

    /// Takes what the last step did to `track` ([`Track::finish`] called). Returns the end it came off at, if it did in
    /// this step.
    pub fn step(&mut self, world: &World, track: &Track) -> Option<End> {
        let h = world.settings().step;
        let forces = track.forces();
        self.thrust = forces.iter().map(|f| f[0].value()).sum();
        if self.off.is_some() {
            return None;
        }
        let run = spans(self.settled.tension, Newtons::new(self.thrust));
        let wrap = Radians::new(core::f64::consts::PI);
        // The runs either side of the sprocket differ by the thrust: it presses its links with their mean.
        let tensions = [0.5 * run.idler.value(), 0.5 * (run.top.value() + run.ground.value())];
        let reach = self.guide.reach().value();
        for (k, (end, tension)) in [End::Idler, End::Sprocket].into_iter().zip(tensions).enumerate() {
            let push = track.end_push(end, &forces);
            let most = held_on(wrap_load(Newtons::new(tension), wrap), self.guide.angle, self.guide.friction);
            let slide = track.end_slide(world, end);
            let (Some(climb), Some(held)) = (self.climbs.get_mut(k), self.held.get_mut(k)) else { continue };
            *climb = climb.step(&self.guide, (push, most), slide, h);
            let climbed = match climb {
                Climb::On(up) if reach > 0.0 => up.value() / reach,
                _ => 1.0,
            };
            *held = Held { push, most, climbed };
            if climb.derailed() && self.off.is_none() {
                self.off = Some(end);
            }
        }
        self.off
    }

    /// Puts the track back on, as a crew does with the grease let out.
    pub fn seat(&mut self) {
        self.climbs = [Climb::seated(); 2];
        self.held = [Held::default(); 2];
        self.off = None;
    }

    /// The end the track came off at, where it is off.
    #[must_use]
    pub const fn off(&self) -> Option<End> {
        self.off
    }

    /// The torque a chain wedged under the rollers holds `track`'s sprocket with, for its brake: none while it is on.
    #[must_use]
    pub fn wedged(&self, track: &Track) -> Option<NewtonMeters> {
        self.off?;
        let load: f64 = track.loads().iter().map(|n| n.value()).sum();
        Some(NewtonMeters::new(WEDGED * load * track.gear().radius.value()))
    }

    /// How the idler's and the sprocket's ends stood over the last step.
    #[must_use]
    pub const fn held(&self) -> &[Held; 2] {
        &self.held
    }

    /// Where the adjuster stands: the static tension, the slack and the spring.
    #[must_use]
    pub const fn settled(&self) -> &Settled {
        &self.settled
    }

    /// How far the top run's longest span hangs under the tension it runs at: the static one, and the thrust's in
    /// reverse.
    #[must_use]
    pub fn sag(&self) -> Meters {
        let top = spans(self.settled.tension, Newtons::new(self.thrust)).top;
        sag(self.gear.weight, longest(&self.gear), top)
    }
}

/// The longest span of the top run.
fn longest(gear: &Undercarriage) -> Meters {
    gear.spans.iter().copied().fold(Meters::new(0.0), |a, b| if b > a { b } else { a })
}

/// How far the longest span hangs with the adjuster at `settled`.
fn hang(gear: &Undercarriage, settled: &Settled) -> Meters {
    sag(gear.weight, longest(gear), settled.tension)
}

impl Track {
    /// The ground's push across the [`SHOES`] shoes nearest `end`, `forces` the stations' own.
    fn end_push(&self, end: End, forces: &[[Newtons; 2]]) -> Newtons {
        let mut left = SHOES * self.plate.pitch.value() / self.cell.max(1e-9);
        let mut push = 0.0;
        // The stations in their order along the track, front first.
        let mut take = |k: &usize| {
            let share = left.clamp(0.0, 1.0);
            left -= share;
            push += share * forces.get(*k).map_or(0.0, |f| f[1].value());
        };
        match end {
            End::Idler => self.order.iter().for_each(&mut take),
            End::Sprocket => self.order.iter().rev().for_each(&mut take),
        }
        Newtons::new(push)
    }

    /// How fast `end` slides across the ground: the frame's own velocity there, across the track.
    fn end_slide(&self, world: &World, end: End) -> MetersPerSecond {
        let place = match end {
            End::Idler => self.order.first(),
            End::Sprocket => self.order.last(),
        };
        let local = place.and_then(|k| self.stations.get(*k)).map(|s| {
            let out = if end == End::Idler { 0.5 } else { -0.5 };
            s.local + self.gear.heading * (out * self.cell)
        });
        let (Some(local), Some(pose), Some((v, w))) =
            (local, world.pose(self.gear.frame), world.velocity(self.gear.frame))
        else {
            return MetersPerSecond::new(0.0);
        };
        let r = pose.rotation * local;
        let across = (pose.rotation * self.gear.heading).cross(DVec3::Y).normalize_or_zero();
        MetersPerSecond::new((v + w.cross(r)).dot(across))
    }
}
