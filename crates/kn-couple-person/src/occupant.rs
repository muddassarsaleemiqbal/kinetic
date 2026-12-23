//! Whoever sits in a cab (`person-motion-interaction.md` §3.1, step 6): one block of their whole mass on the seat while the
//! ride is calm, and all fifteen segments while it is not.
//!
//! - **The block** has the seated body's real mass, centre of mass and inertia, its fifteen segments lumped where they sit, and
//!   rests on the cushion and against the backrest by contact. It costs a tenth of the whole body.
//! - **The whole body** takes its place when their belt's reel locks (0.45 g, or the webbing snatched at 2 g:
//!   [`crate::belt::Belt::step`]), or once they slide a hand's breadth off their place, or over 4 g with no belt on. It starts in the seated posture where the block is, moving
//!   as it moves, and each webbing goes over from the block to the pelvis and the chest, drawn out as far as it was, so the
//!   momentum and the belt's pull carry over. From there it is the drives, the belt and what they strike that decide.
//! - **Back** to the block it goes once the cab has been calm for two seconds and they are still in their seat. Thrown out of it,
//!   they stay whole.
//! - **Their arms** follow what they hold either way ([`Occupant::sit`]), and [`Occupant::figure`] has the block's fifteen segments to
//!   draw it by, so the change is not seen.

use kn_math::{DQuat, DVec3, det, rotation_vector};
use kn_person_body::skeleton::Side;
use kn_person_body::{Joint, Layout, Segment};
use kn_person_interact::reach::{Grip, Torso, reach};
use kn_person_motion::limb::Limb;
use kn_physics::{BodyDesc, BodyId, MassProperties, Pose, Settings, Shape, World};
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, Radians, Seconds};

use crate::belt::{Belt, pass};
use crate::hands::{arm_of, put_arm};
use crate::reduced::lumped;
use crate::rig::{CLOTHED, Person, SpawnError, Start, anchor, stands};

/// Standard gravity, m/s².
const G: f64 = 9.806_65;
/// Over what the cab's acceleration is felt, s: a retractor's ball takes some milliseconds to roll (estimate).
const FEELS: f64 = 0.02;
/// The one that throws who has none, g.
pub const THROWS: f64 = 4.0;
/// How far the block may leave its place before it is the body's own business, m.
const LEFT: f64 = 0.1;
/// Under what it is calm, g, for how long, s, and how near its place the pelvis has to be then, m and rad (estimates).
const CALM: (f64, Seconds) = (0.1, Seconds::new(2.0));
const HOME: (f64, f64) = (0.08, 0.25);
/// How far the trunk's back stands behind the hips, m, and how wide the block is.
const BACK: f64 = 0.14;
const WIDE: f64 = 0.40;
/// How far they lean after what they reach for (estimate: what a belt lets out).
const LEANS: Radians = Radians::new(0.3);
/// Where the belt crosses, from the hips' place on the cushion: the lap's front and the chest's, m.
const LAP: DVec3 = DVec3::new(0.10, 0.12, 0.0);
const CHEST: DVec3 = DVec3::new(0.10, 0.45, 0.0);

/// A place to sit.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Seat {
    /// The cab it is in.
    pub cab: BodyId,
    /// The point of the cushion's top under the hips, x the way they face and y up, in the cab's frame. The backrest stands
    /// [`Seat::BEHIND`] behind it.
    pub hips: Pose,
    /// How far back the trunk leans.
    pub recline: Radians,
    /// Whether they wear the belt.
    pub belted: bool,
}

impl Seat {
    /// How far the backrest stands behind the hips, m.
    pub const BEHIND: f64 = BACK;
}

/// What they are in the world.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
enum Sitting {
    Block(BodyId),
    Whole(Box<Person>),
}

/// The seated body as it is made: its posture and its block.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
struct Made {
    /// The posture's joint offsets, and the pelvis from the hips' place.
    offsets: [DQuat; 14],
    pelvis: Pose,
    /// The block's mass and size, and its centre from the hips' place.
    mass: (Kilograms, [KilogramMetersSquared; 3]),
    size: DVec3,
    centre: DVec3,
}

/// Someone in a seat.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Occupant {
    /// Their seat.
    pub seat: Seat,
    layout: Layout,
    group: u32,
    made: Made,
    /// The posture's joint offsets with the arms where they are now.
    offsets: [DQuat; 14],
    sitting: Sitting,
    belt: Option<Belt>,
    /// The cab's velocity at the last step, what it is felt to do, m/s², and how long it has been calm.
    last: Option<DVec3>,
    felt: DVec3,
    calm: Seconds,
    changes: u32,
}

impl Made {
    /// Sits `layout` down in a world of its own, leaned back by `recline`.
    fn new(layout: &Layout, recline: Radians) -> Result<Self, SpawnError> {
        let mut own = World::new(Settings::default());
        let at = (Pose::at(DVec3::ZERO), DVec3::Y);
        let person = Person::spawn_from(&mut own, layout.clone(), at, 1, None)?;
        let offsets = person.seated_posture(&own, recline.value()).offsets;
        let hip = |j: Joint| person.anchors.get(j.index()).copied().unwrap_or(DVec3::ZERO);
        let hips = 0.5 * (hip(Joint::HipLeft) + hip(Joint::HipRight));
        // The thighs lie on the cushion.
        let thigh = layout.segment(Segment::ThighLeft).map_or(0.0, |t| match t.shape {
            Shape::Capsule { radius, .. } => radius.value(),
            _ => 0.0,
        });
        let pelvis = Pose { position: DVec3::Y * thigh - person.upright * hips, rotation: person.upright };
        let start = Start { offsets, pelvis, moving: [DVec3::ZERO; 3] };
        let person = Person::spawn_from(&mut own, layout.clone(), at, 2, Some(&start))?;
        let (mass, centre, inertia) = lumped(layout, |s| person.body(s.segment).and_then(|b| own.pose(b)));
        // A block that reaches as far under its centre as the cushion and as far behind it as the backrest.
        let size = DVec3::new(2.0 * (centre.x + BACK), 2.0 * centre.y, WIDE);
        let mass = (Kilograms::new(mass), inertia.map(KilogramMetersSquared::new));
        Ok(Self { offsets, pelvis, mass, size, centre: centre.with_z(0.0) })
    }

    /// Puts the block in the world with its hips' place at `place`, moving at `velocity` and turning at `spin`.
    fn block(&self, world: &mut World, place: &Pose, [velocity, spin]: [DVec3; 2]) -> Result<BodyId, SpawnError> {
        let at = place.compose(&Pose::at(self.centre));
        let (mass, inertia) = self.mass;
        let volume = CubicMeters::new(self.size.element_product());
        let mut desc = BodyDesc::dynamic(Shape::cuboid(self.size), CLOTHED, at).with_mass(MassProperties {
            mass,
            inertia,
            volume,
        });
        (desc.velocity, desc.angular_velocity) = (velocity, spin);
        world.add_body(&desc).map_err(|_| SpawnError::Body)
    }
}

impl Occupant {
    /// Sits someone of `layout` down in `seat`, in collision group `group`, moving as their cab does.
    ///
    /// # Errors
    ///
    /// A cab the world does not have, or a body it refuses.
    pub fn new(world: &mut World, seat: Seat, layout: Layout, group: u32) -> Result<Self, SpawnError> {
        let made = Made::new(&layout, seat.recline)?;
        let place = world.pose(seat.cab).ok_or(SpawnError::Body)?.compose(&seat.hips);
        let moving = Self::riding(world, seat.cab, place.transform_point(made.centre)).ok_or(SpawnError::Body)?;
        let block = made.block(world, &place, moving)?;
        world.set_group(block, group);
        let (last, felt, calm) = (None, DVec3::ZERO, Seconds::new(0.0));
        let sitting = Sitting::Block(block);
        let offsets = made.offsets;
        let mut it = Self { seat, layout, group, made, offsets, sitting, belt: None, last, felt, calm, changes: 0 };
        it.buckle(world, &place)?;
        Ok(it)
    }

    /// The velocity and turning of the point `at` of `cab`.
    fn riding(world: &World, cab: BodyId, at: DVec3) -> Option<[DVec3; 2]> {
        let (v, w) = world.velocity(cab)?;
        Some([v + w.cross(at - world.pose(cab)?.position), w])
    }

    /// Where a belt crosses them, the hips' place at `place`: the lap's body and point, and the chest's.
    fn across(&self, place: &Pose) -> Result<[(BodyId, DVec3); 2], SpawnError> {
        let [lap, chest] = [LAP, CHEST].map(|p| place.transform_point(p));
        Ok(match &self.sitting {
            Sitting::Block(b) => [(*b, lap), (*b, chest)],
            Sitting::Whole(p) => {
                let of = |s: Segment| p.body(s).ok_or(SpawnError::Body);
                [(of(Segment::Pelvis)?, lap), (of(Segment::Torso)?, chest)]
            }
        })
    }

    /// Puts the belt on afresh, if they wear one, its reel free, the hips' place at `place`.
    fn buckle(&mut self, world: &mut World, place: &Pose) -> Result<(), SpawnError> {
        if let Some(old) = self.belt.take() {
            old.unbuckle(world);
        }
        if self.seat.belted {
            let across = self.across(place)?;
            self.belt = Some(pass(world, self.seat.cab, across, place.rotation * DVec3::X, [0.0; 2])?);
        }
        Ok(())
    }

    /// The hips' place on the cushion, world, as they have it now.
    #[must_use]
    pub fn place(&self, world: &World) -> Option<Pose> {
        let (body, from) = match &self.sitting {
            Sitting::Block(b) => (*b, Pose::at(self.made.centre)),
            Sitting::Whole(p) => (p.body(Segment::Pelvis)?, self.made.pelvis),
        };
        Some(world.pose(body)?.compose(&from.inverse()))
    }

    /// How far that is from the seat's, m, along its own axes, and how far they have turned in it, rad.
    #[must_use]
    pub fn off(&self, world: &World) -> Option<(DVec3, f64)> {
        let seat = world.pose(self.seat.cab)?.compose(&self.seat.hips);
        let now = self.place(world)?;
        let turned = rotation_vector(seat.rotation.inverse() * now.rotation).length();
        Some((seat.rotation.inverse() * (now.position - seat.position), turned))
    }

    /// All fifteen segments, while they are.
    #[must_use]
    pub fn whole(&self) -> Option<&Person> {
        match &self.sitting {
            Sitting::Whole(p) => Some(p),
            Sitting::Block(_) => None,
        }
    }

    /// Their block, while they are one.
    #[must_use]
    pub fn block(&self) -> Option<BodyId> {
        match self.sitting {
            Sitting::Block(b) => Some(b),
            Sitting::Whole(_) => None,
        }
    }

    /// Fires their belt's pretensioner, where one is wired to the airbag module.
    pub fn tighten(&mut self) {
        if let Some(belt) = self.belt.as_mut() {
            belt.fire();
        }
    }

    /// Their belt.
    #[must_use]
    pub fn belt(&self) -> Option<&Belt> {
        self.belt.as_ref()
    }

    /// Puts their belt on, or takes it off.
    ///
    /// # Errors
    ///
    /// A cab the world no longer has.
    pub fn wear(&mut self, world: &mut World, belted: bool) -> Result<(), SpawnError> {
        if belted != self.seat.belted {
            self.seat.belted = belted;
            let place = self.place(world).ok_or(SpawnError::Body)?;
            self.buckle(world, &place)?;
        }
        Ok(())
    }

    /// How often they have been made whole.
    #[must_use]
    pub fn changes(&self) -> u32 {
        self.changes
    }

    /// Before the world's step, after [`Self::prepare`]: they sit, each hand on its grip, left then right, or in their lap
    /// without one. A block's arms are only where it would have them, and which hands reached.
    pub fn sit(&mut self, world: &mut World, grips: [Option<Grip>; 2]) -> [bool; 2] {
        let mut on = [false; 2];
        let sides = [Side::Left, Side::Right].into_iter().zip(grips);
        if let Sitting::Whole(p) = &mut self.sitting {
            let mut posture = p.seated_posture(world, self.seat.recline.value());
            for ((side, grip), on) in sides.zip(&mut on) {
                *on = grip.is_some_and(|g| p.reach_posture(world, side, &g, LEANS, &mut posture).is_ok());
            }
            self.offsets = posture.offsets;
            p.hold(world, &posture);
            return on;
        }
        let Some(place) = self.place(world) else { return on };
        let (standing, leaned) = stands(&self.layout, Pose::at(DVec3::ZERO), DVec3::Y);
        let facing = |s: Segment| standing.get(s.index()).map(|p| p.rotation);
        let poses = self.poses(&place, self.made.offsets);
        let arm = Limb::arm(&self.layout);
        self.offsets = self.made.offsets;
        for ((side, grip), on) in sides.zip(&mut on) {
            let ([shoulder, ..], _) = arm_of(side);
            let at = |j: Joint| {
                let on_parent = anchor(&self.layout, &leaned, &standing, j)?;
                Some(poses.get(j.parent().index())?.transform_point(on_parent))
            };
            let torso = facing(Segment::Torso).zip(poses.get(Segment::Torso.index()));
            let (Some(grip), Some((rest, now)), Some(lumbar), Some(shoulder)) =
                (grip, torso, at(Joint::Lumbar), at(shoulder))
            else {
                continue;
            };
            let torso = Torso { rotation: now.rotation * rest.inverse(), lumbar, shoulder };
            if let Ok(reached) = reach(&arm, side, &torso, &grip, LEANS) {
                put_arm(side, &reached, facing, &mut self.offsets);
                *on = true;
            }
        }
        on
    }

    /// Every segment's pose with the hips' place at `place` and the joints' `offsets`.
    fn poses(&self, place: &Pose, offsets: [DQuat; 14]) -> [Pose; 15] {
        let (standing, leaned) = stands(&self.layout, Pose::at(DVec3::ZERO), DVec3::Y);
        let start = Start { offsets, pelvis: place.compose(&self.made.pelvis), moving: [DVec3::ZERO; 3] };
        start.poses(&self.layout, &leaned, &standing)
    }

    /// Their segments where a block would have them, to draw it by: each one's shape and pose, by [`Segment::index`].
    #[must_use]
    pub fn figure(&self, world: &World) -> Option<[(Shape, Pose); 15]> {
        self.block()?;
        let poses = self.poses(&self.place(world)?, self.offsets);
        let mut all = self.layout.segments.map(|s| (s.shape, Pose::at(DVec3::ZERO)));
        for (slot, pose) in all.iter_mut().zip(poses) {
            slot.1 = pose;
        }
        Some(all)
    }

    /// Before the world's step: what the cab does to them, and whether they are a block or whole for it.
    ///
    /// # Errors
    ///
    /// A body the world refuses.
    pub fn prepare(&mut self, world: &mut World) -> Result<(), SpawnError> {
        let dt = world.settings().step;
        let Some((v, _)) = world.velocity(self.seat.cab) else { return Err(SpawnError::Body) };
        let now = self.last.map_or(DVec3::ZERO, |last| (v - last) / dt.value());
        self.last = Some(v);
        self.felt += (now - self.felt) * det::min(dt.value() / FEELS, 1.0);
        let felt = self.felt.with_y(0.0).length() / G;
        // A retractor's ball rolls whichever way the cab is slowed.
        let locked = self.belt.as_mut().is_some_and(|belt| {
            belt.step(world, felt * G, dt);
            belt.locked
        });
        let (off, turned) = self.off(world).ok_or(SpawnError::Body)?;
        let off = off.length();
        match self.sitting {
            Sitting::Block(block) => {
                if locked || felt > THROWS || off > LEFT {
                    self.make_whole(world, block)?;
                }
            }
            Sitting::Whole(_) => {
                let calm = felt < CALM.0 && off < HOME.0 && turned < HOME.1;
                self.calm = if calm { self.calm + dt } else { Seconds::new(0.0) };
                if self.calm > CALM.1 {
                    self.lump(world)?;
                }
            }
        }
        Ok(())
    }

    /// The whole body in the block's place, moving as it does.
    fn make_whole(&mut self, world: &mut World, block: BodyId) -> Result<(), SpawnError> {
        let place = self.place(world).ok_or(SpawnError::Body)?;
        let (Some(at), Some((v, w))) = (world.pose(block), world.velocity(block)) else { return Err(SpawnError::Body) };
        let pelvis = place.compose(&self.made.pelvis);
        let start = Start { offsets: self.offsets, pelvis, moving: [v, w, at.position] };
        let ahead = (place.rotation * DVec3::X).with_y(0.0).normalize_or(DVec3::X);
        let standing = Pose { position: place.position, rotation: DQuat::from_rotation_arc(DVec3::X, ahead) };
        let person = Person::spawn_from(world, self.layout.clone(), (standing, DVec3::Y), self.group, Some(&start))?;
        self.sitting = Sitting::Whole(Box::new(person));
        // The belt goes over as it is, locked, before the block it held goes.
        if let Some(belt) = self.belt {
            let across = self.across(&place)?;
            self.belt = Some(belt.over(world, self.seat.cab, across, place.rotation * DVec3::X)?);
        }
        world.remove_body(block);
        self.calm = Seconds::new(0.0);
        self.changes += 1;
        Ok(())
    }

    /// The block in the whole body's place, its centre of mass over the seat where theirs is and moving with it.
    fn lump(&mut self, world: &mut World) -> Result<(), SpawnError> {
        let Sitting::Whole(person) = &self.sitting else { return Ok(()) };
        let person = person.clone();
        let place = self.place(world).ok_or(SpawnError::Body)?;
        // No deeper in the cushion than the seat has it: the block does not give as thighs do.
        let seat = world.pose(self.seat.cab).ok_or(SpawnError::Body)?.compose(&self.seat.hips);
        let up = seat.rotation * DVec3::Y;
        let sunk = det::max((seat.position - place.position).dot(up), 0.0);
        let (centre, v) = person.centre_of_mass(world);
        let mut place = Pose { position: place.position + up * sunk, rotation: seat.rotation };
        let short = centre - place.transform_point(self.made.centre);
        place.position += short - up * short.dot(up);
        let w = world.velocity(self.seat.cab).map_or(DVec3::ZERO, |v| v.1);
        let block = self.made.block(world, &place, [v, w])?;
        world.set_group(block, self.group);
        self.sitting = Sitting::Block(block);
        // Sat back, the reel has let go.
        self.buckle(world, &place)?;
        for b in Segment::ALL.into_iter().filter_map(|s| person.body(s)) {
            world.remove_body(b);
        }
        Ok(())
    }
}
