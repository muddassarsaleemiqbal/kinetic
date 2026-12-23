//! One tree through its life: planted, raised, down.

use kn_math::{DVec3, det};
use kn_physics::{BodyId, ExternalKind, JointId, Pose, RowSide, World};
use kn_tree::{Anchorage, Bed, Crown, Plate, Roots, Stem};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond};

use crate::look::onto;
use crate::raise::{Raised, turned};
use crate::touch::{self, Mover};

/// The wind's pull on the roots, as a share of the most they hold, from which a tree is raised to sway.
const STIRS: f64 = 0.03;
/// How slowly a raised tree moves, rad/s, and for how many steps, before it is put away again.
const STILL: f64 = 1e-4;
const QUIET: u32 = 480;
/// The lean from which it falls as a body among others, its stem touching what it meets, rad; and the one at which its roots
/// are out and let it lie.
const FALLS: f64 = 0.35;
const LIES: f64 = 1.3;
/// The share of critical a swaying conifer's own damping comes to (Moore and Maguire 2004 found less than 0.05; the crown's drag adds the
/// rest).
const DAMPED: f64 = 0.04;

/// A tree as it is planted.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Planted {
    /// Its stem.
    pub stem: Stem,
    /// What it stands in.
    pub bed: Bed,
    /// How deep its roots reach.
    pub deep: Meters,
    /// How far the ground is soaked, 0 for drained and 1 for full of water.
    pub soaked: f64,
    /// Where it stands: the middle of its foot on the ground (world).
    pub foot: DVec3,
}

/// The air round the trees.
pub struct Air<'a> {
    /// Its density.
    pub density: KilogramsPerCubicMeter,
    /// Its velocity at a place (world), m/s.
    pub wind: &'a dyn Fn(DVec3) -> DVec3,
}

/// How a tree went.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum How {
    /// Its stem broke, so far up.
    Snapped(Meters),
    /// Its roots turned out of the ground.
    Uprooted,
    /// It was sawn, so far up.
    Sawn(Meters),
    /// It was sawn, and split up its grain from there: how far up the cut was, and how far over that the split went.
    Split(Meters, Meters),
}

/// What is left of a tree that is down.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Down {
    /// How it went.
    pub how: How,
    /// Its stump, where one stands.
    pub stump: Option<BodyId>,
    /// How far up its stem its log begins: over the break or the saw's cut, or where logs were cut off it since.
    pub from: Meters,
    /// Its log, crown and all, and how the tree's own axes lie in it, its foot at their origin and its way up `y`.
    pub log: BodyId,
    /// Those axes.
    pub axes: Pose,
    /// The halves of a stem that split.
    pub split: Option<Halves>,
}

/// What a split leaves of a stem under where it ends.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Halves {
    /// The half on the stump, a body that stands.
    pub stands: BodyId,
    /// The half that went with the tree: its size, its thickness first, and where it is in the tree's own axes.
    pub hangs: (DVec3, Pose),
}

/// A tree's place in its life.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) enum State {
    /// Standing, no body in the world.
    Still,
    /// Standing, or on its way down, as a body.
    Raised(Raised),
    /// Down.
    Down(Down),
}

/// A tree.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Tree {
    /// As it was planted.
    pub planted: Planted,
    /// Its crown.
    pub crown: Crown,
    /// What holds it up, and how far that has given.
    pub anchorage: Anchorage,
    pub(crate) state: State,
    /// The hinge a sawn one goes over.
    pub(crate) hinge: Option<JointId>,
}

impl Planted {
    /// The plate of roots and soil it brings up if it is turned out.
    #[must_use]
    pub fn plate(&self) -> Plate {
        Plate::new(self.stem.breast(), self.bed, self.deep, self.soaked)
    }
}

impl Tree {
    /// A tree standing as it was `planted`.
    #[must_use]
    pub fn new(planted: Planted) -> Self {
        let crown = Crown::of(&planted.stem);
        let roots = Roots::new(&planted.stem, planted.bed, planted.deep, planted.soaked);
        let anchorage = Anchorage::new(roots, planted.stem.stiffness(crown.middle));
        Self { planted, crown, anchorage, state: State::Still, hinge: None }
    }

    /// What is left of it, once it is down.
    #[must_use]
    pub const fn down(&self) -> Option<&Down> {
        if let State::Down(down) = &self.state { Some(down) } else { None }
    }

    /// Its body, while it has one.
    #[must_use]
    pub const fn body(&self) -> Option<BodyId> {
        match &self.state {
            State::Still => None,
            State::Raised(r) => Some(r.body),
            State::Down(d) => Some(d.log),
        }
    }

    /// Its body, while it has one, its own axes in that and from how far up them its stem goes.
    pub(crate) const fn body_axes(&self) -> Option<(BodyId, Pose, Meters)> {
        let whole = Meters::new(0.0);
        match &self.state {
            State::Still => None,
            State::Raised(r) => Some((r.body, r.axes, whole)),
            State::Down(d) => Some((d.log, d.axes, d.from)),
        }
    }

    /// Whether its roots are coming out of the ground, or have: their plate ([`Planted::plate`]) turns up with it.
    #[must_use]
    pub const fn turns_out(&self) -> bool {
        match &self.state {
            State::Still => false,
            State::Raised(r) => r.tips,
            State::Down(d) => matches!(d.how, How::Uprooted),
        }
    }

    /// How far `body`'s front has folded on it, while that stands against it.
    #[must_use]
    pub fn folded(&self, body: BodyId) -> Meters {
        let State::Raised(r) = &self.state else { return Meters::new(0.0) };
        Meters::new(r.touches.iter().find(|t| t.body == body).map_or(0.0, |t| t.folded))
    }

    /// How far it leans, rad about the world's `x` and `z`.
    #[must_use]
    pub fn lean(&self, world: &World) -> [f64; 2] {
        match &self.state {
            State::Raised(r) => r.lean(world).unwrap_or(self.anchorage.set),
            _ => self.anchorage.set,
        }
    }

    /// Where its stem is `up` over its foot, world; none where that is gone.
    #[must_use]
    pub fn up(&self, world: &World, up: Meters) -> Option<DVec3> {
        let axes = match self.body_axes() {
            None => Pose::new(self.planted.foot, turned(self.anchorage.set)),
            Some((body, axes, from)) if from <= up => onto(world.pose(body)?, &axes),
            Some(_) => return None,
        };
        Some(axes.transform_point(DVec3::Y * up.value()))
    }

    /// Before a step, and before [`Self::before`]: a line pulls it with `force`, N, made fast `up` over its foot. It is raised for that. False where the world refused it.
    pub fn haul(&mut self, world: &mut World, up: Meters, force: DVec3) -> bool {
        if matches!(self.state, State::Still) {
            let Some(raised) = Raised::new(world, self) else { return false };
            self.state = State::Raised(raised);
        }
        let (Some(at), Some(body)) = (self.up(world, up), self.body()) else { return false };
        world.apply_force(body, force, at);
        true
    }

    /// Before a step: raises it where one of `movers`, the bodies that could run into it, comes near or `air` loads it, and sets what
    /// holds it, what the wind does to it and what meets it. False where the world refused a part.
    pub fn before(&mut self, world: &mut World, movers: &[Mover], air: &Air<'_>) -> bool {
        if matches!(self.state, State::Still) {
            let up = self.crown.middle.value();
            let wind = level((air.wind)(self.planted.foot + DVec3::Y * up)).length();
            let push = self.crown.push(air.density, MetersPerSecond::new(wind)).value();
            let blown = push * up > STIRS * self.anchorage.roots.most.value();
            if !(blown || movers.iter().any(|&m| touch::near(world, m.body, self.planted.foot))) {
                return true;
            }
            let Some(raised) = Raised::new(world, self) else { return false };
            self.state = State::Raised(raised);
        }
        let Self { planted, crown, anchorage, state, .. } = self;
        let State::Raised(raised) = state else { return true };
        let (Some(lean), Some(pose)) = (raised.lean(world), world.pose(raised.body)) else { return false };
        let middle = pose.transform_point(raised.axes.transform_point(DVec3::Y * crown.middle.value()));
        let (v, w) = world.velocity(raised.body).unwrap_or((DVec3::ZERO, DVec3::ZERO));
        let blows = level((air.wind)(middle) - (v + w.cross(middle - pose.position)));
        let push = crown.push(air.density, MetersPerSecond::new(blows.length())).value();
        if push > 0.0 {
            world.apply_force(raised.body, blows.normalize_or_zero() * push, middle);
        }
        // What holds it now, as two springs about level axes through its foot that go on from there.
        let holds = anchorage.holds(lean);
        raised.held = holds;
        let k = anchorage.stiffness().value();
        let c = 2.0 * DAMPED * det::sqrt(k * raised.about);
        let most = anchorage.roots.most.value();
        let foot = pose.transform_point(raised.axes.position);
        let mut fine = true;
        for ((row, axis), holds) in raised.rows.iter().zip([DVec3::X, DVec3::Z]).zip(holds) {
            let side = [RowSide::Body { body: raised.body, force: DVec3::ZERO, point: foot, moment: axis }];
            let kind = ExternalKind::Compliant { stiffness: k, damping: c, position: holds / k, least: -most, most };
            fine &= world.set_external_row_sides(*row, &side) && world.set_external_row(*row, kind);
        }
        let leans = det::hypot(lean[0], lean[1]);
        if leans < FALLS {
            fine &= raised.meet(world, (&planted.stem, foot), movers);
        } else {
            raised.fall(world);
            if anchorage.roots.turned() >= 1.0 {
                raised.tip(world, planted.plate().reach);
            }
        }
        fine
    }

    /// After a step: what broke, what let go, and whether it is still again. How it went, in the step it went.
    pub fn after(&mut self, world: &mut World) -> Option<How> {
        self.closes(world);
        let State::Raised(raised) = &mut self.state else { return None };
        let stem = self.planted.stem;
        let lean = raised.lean(world)?;
        let leans = det::hypot(lean[0], lean[1]);
        if let Some(up) = raised.struck(world, &stem) {
            return self.snap(world, up);
        }
        // Bent by the wind on its crown, or by what leans on it lower down, whichever bends it more.
        let lever = raised.lever(world).unwrap_or(self.crown.middle);
        let (at, force) = stem.breaks(lever);
        if det::hypot(raised.held[0], raised.held[1]) >= force.value() * lever.value() {
            return self.snap(world, at);
        }
        if leans >= LIES {
            return self.uproot(world);
        }
        let turns = world.velocity(raised.body).map_or(0.0, |(_, w)| w.length());
        raised.still = if turns < STILL && raised.touches.is_empty() { raised.still + 1 } else { 0 };
        if raised.still > QUIET {
            raised.put_away(world);
            self.state = State::Still;
        }
        None
    }
}

/// `v` along the ground.
pub(crate) fn level(v: DVec3) -> DVec3 {
    DVec3::new(v.x, 0.0, v.z)
}
