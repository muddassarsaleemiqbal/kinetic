//! What keeps a track on its idler and its sprocket (`tracks.md` §3.2, §6.1): the chain's tension from its grease
//! adjuster, the flanges it is held against, and the climb over them when the ground pushes an end sideways harder than
//! they hold. The analytic belt's tier; at full detail the links' own contact with the flanges decides it.
//!
//! After each step ([`Guides::step`]) each end of the run takes the ground's push across the shoes nearest it, the end
//! three as `tracks.md` §6.1 counts them, against Nadal's limit at the load the chain's runs press it down with
//! (`kn_track::detrack`), and climbs by as far as the end slides across the ground. Over the flange's height the track
//! is off: its sprocket drives nothing, and the chain lies wedged under the rollers, so that side drags until it is put
//! back ([`Guides::seat`]).
//!
//! What gets between the chain and its wheels takes its slack (`tracks.md` §3.2). A stone caught at an end
//! ([`Guides::catch`]) rides round it between a link and the wheel for half a turn and drops out behind; sticky clay
//! cakes on both wheels as the chain runs through it ([`Guides::stand_in`]) and stays until it is dug out
//! ([`Guides::clean`]). A chain given its joints ([`Guides::wearing`]) wears longer in them as it runs and hangs slacker,
//! and dry joints and seized rollers drag ([`Guides::drag`]). A rubber band's own stretch is its tension, which its drum
//! drives by ([`banded`]). The chain tightens over them, and past the recoil spring's preload drives the idler back.

use kn_math::DVec3;
use kn_physics::World;
use kn_terrain_soil::{SoilKind, sticks};
use kn_track::detrack::{Climb, Guide, held_on, wrap_load};
use kn_track::running::{Joint, Seal, Settled, Sprocket, Undercarriage, WORN_OUT, bridged, caked, sag, seized_roller};
use kn_units::{CubicMeters, Meters, MetersPerSecond, NewtonMeters, Newtons, Radians};

use super::Track;

mod banded;
mod teeth;

use banded::Belt;

/// The shoes at an end whose sideways push the end's flange takes.
const SHOES: f64 = 3.0;
/// The friction a wedged chain drags on the rollers with: dry steel on steel, 0.6 (Meriam & Kraige, *Statics*, 7th ed.,
/// 2012, Table D/1, static).
const WEDGED: f64 = 0.6;
/// The stretch the adjuster is set anew for: a thousandth of a chain's life.
const STRETCHED: f64 = 1e-3 * WORN_OUT;
/// How thick clay cakes on the sprocket and the idler, m, and the runs of the whole chain in which all but `1/e` of it
/// does: choices of this design, half a centimetre in a day's few runs to and fro.
const CAKED: f64 = 0.005;
const CAKING: f64 = 10.0;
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

/// What of a track's running gear wears and seizes ([`Guides::wearing`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wearing {
    /// The chain's joints.
    pub joint: Joint,
    /// What keeps the grit out of them.
    pub seal: Seal,
    /// The bottom rollers' shaft and tread diameters.
    pub roller: [Meters; 2],
    /// How many there are.
    pub rollers: usize,
}

/// A track's wear.
#[derive(Clone, Debug, PartialEq)]
struct Worn {
    gear: Wearing,
    /// The chain's length when new.
    new: Meters,
    /// How much longer it is for its length, and how much of that the adjuster has been set for.
    stretch: f64,
    set: f64,
    /// Which rollers' bearings have run dry, front first.
    seized: Vec<bool>,
}

/// A stone riding round between the chain and a wheel.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Stone {
    end: End,
    thick: Meters,
    /// How much chain has gone round since it was caught.
    ridden: f64,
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
    stone: Option<Stone>,
    /// How thick the clay is on the wheels, and whether the chain runs in more of it.
    mud: f64,
    sticky: bool,
    worn: Option<Worn>,
    belt: Belt,
    teeth: Option<Sprocket>,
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
            stone: None,
            mud: 0.0,
            sticky: false,
            worn: None,
            belt: Belt::default(),
            teeth: None,
        })
    }

    /// Lets `volume` of grease out of the adjuster (in, where negative), as far as the chain still fits.
    pub fn bleed(&mut self, volume: CubicMeters) {
        let grease = (self.grease - volume.value()).max(0.0);
        if let Some(settled) = self.gear.settle_over(CubicMeters::new(grease), self.taken()) {
            self.grease = grease;
            self.settled = settled;
        }
    }

    /// The chain's slack that the stone and the mud on its wheels take.
    fn taken(&self) -> Meters {
        let stone = self.stone.map_or(Meters::new(0.0), |s| {
            let radius = if s.end == End::Idler { self.gear.idler } else { self.gear.sprocket };
            bridged(s.thick, radius)
        });
        let mud = caked(Meters::new(self.mud));
        stone + mud + mud
    }

    /// Sets the adjuster to what is on its wheels now. False where the chain cannot go over it with its spring solid.
    fn resettle(&mut self) -> bool {
        let settled = self.gear.settle_over(CubicMeters::new(self.grease), self.taken());
        if let Some(settled) = settled {
            self.settled = settled;
        }
        settled.is_some()
    }

    /// A stone `thick` metres thick is caught between the chain and the wheel at `end`, in place of any there. False
    /// where the chain cannot go over it: it is crushed or spat out.
    pub fn catch(&mut self, end: End, thick: Meters) -> bool {
        self.stone = (thick.value() > 0.0).then_some(Stone { end, thick, ridden: 0.0 });
        let held = self.resettle();
        if !held {
            self.stone = None;
            let _ = self.resettle();
        }
        held
    }

    /// The soil the chain runs through from now on: `kind`, its pores filled to `saturation`.
    pub fn stand_in(&mut self, kind: SoilKind, saturation: f64) {
        self.sticky = sticks(kind, saturation);
        self.belt.stand_in(kind, saturation);
    }

    /// Digs the clay off its wheels, as a crew does at the end of a day.
    pub fn clean(&mut self) {
        self.mud = 0.0;
        self.belt.wipe();
        let _ = self.resettle();
    }

    /// How thick the clay on its sprocket and idler is.
    #[must_use]
    pub const fn mud(&self) -> Meters {
        Meters::new(self.mud)
    }

    /// The same guides on running gear that wears: its chain lengthens in its joints as it runs, and hangs slacker until
    /// grease is pumped in ([`Guides::bleed`] of less than nothing).
    #[must_use]
    pub fn wearing(mut self, gear: Wearing) -> Self {
        let seized = vec![false; gear.rollers];
        self.worn = Some(Worn { gear, new: self.gear.chain, stretch: 0.0, set: 0.0, seized });
        self
    }

    /// How much longer its chain is than new, as a share: worn out at [`WORN_OUT`].
    #[must_use]
    pub fn stretch(&self) -> f64 {
        self.worn.as_ref().map_or(0.0, |w| w.stretch)
    }

    /// Wears its chain to `stretch` and its joints' seals to `seal`: a used machine.
    pub fn wear_to(&mut self, stretch: f64, seal: Seal) {
        if let Some(worn) = &mut self.worn {
            worn.gear.seal = seal;
            worn.stretch = stretch.max(0.0);
        }
        self.lengthen();
    }

    /// The bearing of bottom roller `roller`, front first, runs dry. False where there is no such roller.
    pub fn seize(&mut self, roller: usize) -> bool {
        let found = self.worn.as_mut().and_then(|w| w.seized.get_mut(roller));
        if let Some(seized) = found {
            *seized = true;
            return true;
        }
        false
    }

    /// Gives the running gear the length its chain has worn to.
    fn lengthen(&mut self) {
        if let Some(worn) = &mut self.worn {
            worn.set = worn.stretch;
            self.gear.chain = worn.new * (1.0 + worn.stretch);
            let _ = self.resettle();
        }
    }

    /// The chain wears in its joints as `travel` metres of it run at `tension`.
    fn wear(&mut self, tension: Newtons, travel: f64) {
        let Some(worn) = &mut self.worn else { return };
        let wheels = [self.gear.sprocket, self.gear.idler];
        worn.stretch += worn.gear.joint.stretch((worn.new, wheels), (tension, Meters::new(travel)), worn.gear.seal);
        if worn.stretch - worn.set > STRETCHED {
            self.lengthen();
        }
    }

    /// What `track`'s dry joints and seized rollers drag on its chain, over what Bekker's law gives a sound one: for
    /// [`Track::set_drag`].
    #[must_use]
    pub fn drag(&self, track: &Track) -> Newtons {
        let Some(worn) = &self.worn else { return Newtons::new(0.0) };
        let run = self.runs();
        let mean = Newtons::new(0.5 * (run.top.value() + run.ground.value()));
        let joints = worn.gear.joint.drag([self.gear.sprocket, self.gear.idler], mean, worn.gear.seal);
        // Each roller bears its share of the stations nearest it, front first.
        let loads = track.loads();
        let load: f64 = loads.iter().map(|n| n.value()).sum();
        let count = u32::try_from(worn.seized.len()).map_or(1.0, f64::from);
        let [shaft, tread] = worn.gear.roller;
        let each = Newtons::new(load / count.max(1.0));
        worn.seized.iter().filter(|s| **s).fold(joints, |sum, _| sum + seized_roller(each, shaft, tread))
    }

    /// The chain runs `travel` metres on: the stone rides round and drops out, and clay cakes on.
    fn ride(&mut self, travel: f64) {
        let mut changed = false;
        if let Some(stone) = &mut self.stone {
            stone.ridden += travel;
            let radius = if stone.end == End::Idler { self.gear.idler } else { self.gear.sprocket };
            if stone.ridden.abs() > core::f64::consts::PI * radius.value() {
                self.stone = None;
                changed = true;
            }
        }
        let runs = travel.abs() / self.gear.chain.value().max(1e-9);
        self.belt.ride(runs);
        if self.sticky && runs > 0.0 {
            let mud = self.mud + (CAKED - self.mud) * (1.0 - libm::exp(-runs / CAKING));
            let before = core::mem::replace(&mut self.mud, mud);
            if !self.resettle() {
                // No more goes on than the chain runs over.
                self.mud = before;
            }
        }
        if changed {
            let _ = self.resettle();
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
        let travel = track.belt_speed().value() * h.value();
        self.ride(travel);
        let run = self.runs();
        self.wear(Newtons::new(0.5 * (run.top.value() + run.ground.value())), travel);
        if self.belt.breaks(self.gear.cords, &run) {
            self.off = Some(End::Sprocket);
            return self.off;
        }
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

    /// Puts the track back on, as a crew does with the grease let out, or a new band for one that snapped.
    pub fn seat(&mut self) {
        self.climbs = [Climb::seated(); 2];
        self.held = [Held::default(); 2];
        self.off = None;
        self.belt.mend();
    }

    /// The end the track came off at, where it is off.
    #[must_use]
    pub const fn off(&self) -> Option<End> {
        self.off
    }

    /// The torque a chain wedged under the rollers holds `track`'s sprocket with, for its brake: none while it is on, and no torque
    /// where its band has snapped and lies behind.
    #[must_use]
    pub fn wedged(&self, track: &Track) -> Option<NewtonMeters> {
        self.off?;
        if self.snapped() {
            return Some(NewtonMeters::new(0.0));
        }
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
        let top = self.runs().top;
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

#[cfg(test)]
mod tests {
    use kn_track::running::Recoil;
    use kn_units::{NewtonsPerMeter, SquareMeters};

    use super::*;

    /// A 20 t excavator's side, as `kn_track::running`'s tests', its top run set to hang 45 mm.
    fn guides() -> Guides {
        let m = Meters::new;
        let gear = Undercarriage {
            cords: None,
            chain: m(49.0 * 0.19),
            sprocket: m(0.38),
            idler: m(0.36),
            centres: m(3.45),
            weight: NewtonsPerMeter::new(2450.0),
            spans: vec![m(1.2), m(1.1), m(1.2)],
            cylinder: SquareMeters::new(core::f64::consts::PI * 0.05 * 0.05),
            recoil: Recoil { preload: Newtons::new(120e3), stiffness: NewtonsPerMeter::new(4.0e6), stroke: m(0.12) },
        };
        let guide = Guide { angle: Radians::new(core::f64::consts::FRAC_PI_3), height: m(0.04), friction: 0.3 };
        Guides::new(gear, guide, m(0.045)).unwrap()
    }

    /// A stone caught at the sprocket kicks the idler back, rides round for half a turn of the sprocket, `π r = 1.19 m`
    /// of chain, and lets it out again; one no spring gives way for never goes in.
    #[test]
    fn a_stone_rides_round_the_sprocket_and_drops_out() {
        let mut g = guides();
        let set = *g.settled();
        assert!(g.catch(End::Sprocket, Meters::new(0.06)));
        assert!(g.settled().recoil.value() > 0.01, "{:?}", g.settled());
        assert!(g.settled().tension.value() > 80e3);
        let mut rode = 0.0;
        while g.stone.is_some() {
            g.ride(0.01);
            rode += 0.01;
        }
        assert!((rode - core::f64::consts::PI * 0.38).abs() < 0.02, "{rode}");
        assert_eq!(*g.settled(), set);
        assert!(!g.catch(End::Idler, Meters::new(0.5)));
        assert_eq!(*g.settled(), set);
    }

    /// Run through sticky clay the chain tightens as it cakes on, though not in sand, until it is dug clean.
    #[test]
    fn clay_cakes_on_the_wheels_and_tightens_the_chain() {
        let mut g = guides();
        let set = *g.settled();
        g.stand_in(SoilKind::Sand, 0.75);
        g.ride(100.0);
        assert_eq!(*g.settled(), set);
        g.stand_in(SoilKind::Clay, 0.75);
        let mut last = set.tension.value();
        for _ in 0..200 {
            g.ride(2.0);
            assert!(g.settled().tension.value() >= last);
            last = g.settled().tension.value();
        }
        assert!((g.mud().value() - 0.005).abs() < 1e-4, "{:?}", g.mud());
        assert!(last > 5.0 * set.tension.value(), "{last} from {}", set.tension.value());
        g.clean();
        assert_eq!(*g.settled(), set);
    }
}
