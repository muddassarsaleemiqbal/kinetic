//! Moving ground: a deck servoed along a slider through a motion that repeats (a truck bed driving off and braking,
//! a crane walkway swaying, a boat's deck heaving or pitching), and a worker standing on it, kept up by the fall machine and the
//! balance law (`person-body-balance.md` §2.2, PER-03).
//!
//! The deck is a 20 t steel slab on a slider to a fixed anchor, its speed servoed by the slider's drive
//! (`F = c (v_want − v)`, implicit), as PER-03's tests build it. The worker joins the deck's island (two-way): the
//! one-way staggered coupling of `person.md` §5 is not built yet.

mod sight;

use kn_couple_person::afar::Afar;
use kn_couple_person::{Orders, Person, Posture};
use kn_math::{DQuat, DVec3, det};
use kn_person::body::{Build, Layout, Segment};
use kn_physics::{
    BodyDesc, BodyId, Drive, JointDesc, JointId, JointKind, MassProperties, Material, Pose, Shape, World,
};
use kn_units::{
    KilogramMetersSquared, Kilograms, Meters, NewtonMeterSecondsPerRadian, NewtonMeters, NewtonSecondsPerMeter, Newtons,
};

use super::rail::Rail;
use super::walker::SiteError;

/// The deck's mass, kg: far above the person's.
const DECK_MASS: f64 = 20_000.0;
/// The servo's damping, N·s/m.
const SERVO: f64 = 1.0e8;
/// The deck's size, m.
const DECK_SIZE: DVec3 = DVec3::new(12.0, 0.2, 6.0);
/// The deck's friction against the boot: the pair's 0.75, PER-03's dry deck.
const PAIR: f64 = 0.75;
/// The truck bed's peak acceleration, m/s² (P2's ±3), and its jerk, m/s³ (PER-03 (a)'s 5).
const TRUCK_ACCEL: f64 = 3.0;
const TRUCK_JERK: f64 = 5.0;
/// PER-03 (a)'s truck bed's acceleration, m/s².
const CALM_ACCEL: f64 = 2.0;
/// The truck's top speed, m/s.
const TRUCK_TOP: f64 = 6.0;
/// The crane walkway's sway: ±0.1 m at 0.4 Hz, PER-03 (b)'s.
const SWAY: (f64, f64) = (0.1, 0.4);
/// The boat's heave: ±0.75 m over 6 s, a Force 6 sea's swell (estimate).
const HEAVE: (f64, f64) = (0.75, 1.0 / 6.0);
/// The boat's pitch: ±5° over 6 s in the same sea (estimate), and how long it takes to get going, s.
const PITCH: (f64, f64) = (0.087_266, 1.0 / 6.0);
const GATHERS: f64 = 3.0;
/// Its servo's damping, N·m·s.
const TURNS: f64 = 1.0e10;
/// Steps a fallen rider lies before being replaced: 5 s.
const LIE: u32 = 1_200;
/// The pelvis below this share of its standing height over the deck counts as a fall.
const FALLEN: f64 = 0.55;

/// How a deck moves.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Motion {
    /// A truck bed: off at ±3 m/s² (P2's) to 6 m/s, braking at 3 m/s² to rest, then the same in reverse; 22.4 s a
    /// cycle.
    Truck,
    /// A truck bed driven more gently, at PER-03 (a)'s ±2 m/s², the same way.
    TruckCalm,
    /// A crane walkway swaying across.
    Sway,
    /// A boat's deck heaving.
    Heave,
    /// A boat's deck pitching about its middle.
    Pitch,
    /// A vehicle driving off at 2.5 m/s² to 10 m/s and braking hard at 8 m/s² (an emergency stop, about 0.8 g) to rest, then back the same way.
    Braking,
    /// A tractor's cab on a farm track: its tyres bounce it at 2 to 4 Hz, 1.6 m/s² of it, up and down ([`FIELD`]).
    Field,
}

/// The field's shake: five sines that never come round together, each its rate, 1/s, and its acceleration, m/s².
/// Together 1.6 m/s² RMS, as strong as the harshest class of earth mover that ISO 7096 tests seats for (1.7), its
/// middle at a tractor's bounce on its tyres.
pub const FIELD: [(f64, f64); 5] = [(1.9, 0.7), (2.41, 1.1), (2.93, 1.4), (3.57, 1.0), (4.31, 0.6)];

impl Motion {
    /// The slider's axis, or the hinge's of a pitching deck, world.
    #[must_use]
    pub fn axis(self) -> DVec3 {
        match self {
            Self::Truck | Self::TruckCalm | Self::Braking => DVec3::X,
            Self::Sway | Self::Pitch => DVec3::Z,
            Self::Heave | Self::Field => DVec3::Y,
        }
    }

    /// The speed along the axis at time `t`, m/s, or about it, rad/s.
    #[must_use]
    pub fn speed(self, t: f64) -> f64 {
        match self {
            Self::Truck => truck(t, TRUCK_ACCEL),
            Self::TruckCalm => truck(t, CALM_ACCEL),
            Self::Braking => trip(t, Trip { off: 2.5, brake: 8.0, jerk: 20.0, top: 10.0, cruise: 2.0, rest: 2.0 }),
            Self::Field => FIELD
                .iter()
                .map(|&(f, a)| {
                    let w = core::f64::consts::TAU * f;
                    a / w * det::sin(w * t)
                })
                .sum(),
            Self::Sway => {
                let w = core::f64::consts::TAU * SWAY.1;
                SWAY.0 * w * det::sin(w * t)
            }
            Self::Heave => {
                let w = core::f64::consts::TAU * HEAVE.1;
                HEAVE.0 * w * det::sin(w * t)
            }
            Self::Pitch => {
                let (sin, cos) = det::sin_cos(core::f64::consts::TAU * PITCH.1 * t);
                let left = det::exp(-t / GATHERS);
                PITCH.0 * ((1.0 - left) * core::f64::consts::TAU * PITCH.1 * cos + left / GATHERS * sin)
            }
        }
    }
}

/// A trapezoid of acceleration with jerk-limited ramps: up to `a` over `a / j`, held, down again; the speed reached
/// at `t` into a run lasting `hold` at full acceleration.
fn ramped(t: f64, a: f64, j: f64, hold: f64) -> f64 {
    let r = a / j;
    let total = 2.0 * r + hold;
    let t = t.clamp(0.0, total);
    let up = |s: f64| 0.5 * j * s * s;
    if t < r {
        up(t)
    } else if t < r + hold {
        up(r) + a * (t - r)
    } else {
        let d = total - t;
        2.0 * up(r) + a * hold - up(d)
    }
}

/// A trip out and back: off to its top speed, cruising, braking to rest, resting, then the same backwards.
#[derive(Clone, Copy, Debug)]
pub(super) struct Trip {
    /// The acceleration driving off and braking, m/s², and the jerk of every change, m/s³.
    pub off: f64,
    pub brake: f64,
    pub jerk: f64,
    /// The top speed, m/s, and the time at it and at rest, s.
    pub top: f64,
    pub cruise: f64,
    pub rest: f64,
}

/// A trip's speed at `t`, m/s.
pub(super) fn trip(t: f64, p: Trip) -> f64 {
    let leg = |a: f64| 2.0 * (a / p.jerk) + (p.top / a - a / p.jerk);
    let (off, brake) = (leg(p.off), leg(p.brake));
    let half = off + p.cruise + brake + p.rest;
    let cycle = t.rem_euclid(2.0 * half);
    let (sign, s) = if cycle < half { (1.0, cycle) } else { (-1.0, cycle - half) };
    let v = if s < off {
        ramped(s, p.off, p.jerk, p.top / p.off - p.off / p.jerk)
    } else if s < off + p.cruise {
        p.top
    } else if s < off + p.cruise + brake {
        p.top - ramped(s - off - p.cruise, p.brake, p.jerk, p.top / p.brake - p.brake / p.jerk)
    } else {
        0.0
    };
    sign * v
}

/// The truck bed's speed: off at `accel` to [`TRUCK_TOP`], 4 s at speed, braking at `accel` to rest, 2 s still,
/// then the same backwards.
fn truck(t: f64, accel: f64) -> f64 {
    trip(t, Trip { off: accel, brake: accel, jerk: TRUCK_JERK, top: TRUCK_TOP, cruise: 4.0, rest: 2.0 })
}

/// A deck and its servo.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct Deck {
    /// The slab.
    pub body: BodyId,
    slider: JointId,
    /// How it moves.
    pub motion: Motion,
    /// Its top's height at rest, m.
    top: f64,
}

impl Deck {
    /// A deck centred at `centre` on the ground plane, its top `top` up, moving by `motion`.
    ///
    /// # Errors
    ///
    /// A body or joint the world refuses.
    pub fn new(world: &mut World, centre: DVec3, top: f64, motion: Motion) -> Result<Self, SiteError> {
        let surface = Material { friction: PAIR * PAIR / kn_couple_person::BOOT.friction, ..Material::STEEL };
        let shape = Shape::cuboid(DECK_SIZE);
        let mut mass = MassProperties::of(&shape, &surface);
        let scale = DECK_MASS / mass.mass.value();
        mass.mass = Kilograms::new(DECK_MASS);
        mass.inertia = mass.inertia.map(|i| KilogramMetersSquared::new(i.value() * scale));
        let at = DVec3::new(centre.x, top - 0.5 * DECK_SIZE.y, centre.z);
        let body =
            world.add_body(&BodyDesc::dynamic(shape, surface, Pose::at(at)).with_mass(mass)).map_err(|_| SiteError)?;
        let anchor = world
            .add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, Pose::at(at - DVec3::Y)))
            .map_err(|_| SiteError)?;
        world.ignore_contacts(anchor, body);
        let axis = motion.axis();
        let kind = if motion == Motion::Pitch {
            JointKind::Hinge { limits: None }
        } else {
            JointKind::Slider { limits: None }
        };
        let mut desc = JointDesc::new(kind, DVec3::Y, DVec3::ZERO, axis);
        desc.anchor_parent = DVec3::Y;
        let slider = world.add_joint(anchor, body, &desc).map_err(|_| SiteError)?;
        Ok(Self { body, slider, motion, top })
    }

    /// Servoes the deck to its motion's speed at time `t` for the next step.
    pub fn drive(&self, world: &mut World, t: f64) {
        let v = self.motion.speed(t);
        let drive = if self.motion == Motion::Pitch {
            Drive::Torque { torque: NewtonMeters::new(TURNS * v), damping: NewtonMeterSecondsPerRadian::new(TURNS) }
        } else {
            Drive::Force { force: Newtons::new(SERVO * v), damping: NewtonSecondsPerMeter::new(SERVO) }
        };
        world.set_joint_drive(self.slider, drive);
    }

    /// The deck's top now, m.
    #[must_use]
    pub fn top(&self, world: &World) -> f64 {
        world.pose(self.body).map_or(self.top, |p| p.position.y + 0.5 * DECK_SIZE.y)
    }
}

/// A worker standing on a deck.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Rider {
    /// The body; none of it in the world while they are seen from afar.
    pub person: Person,
    /// Them as one body, while nobody is near.
    afar: Option<Afar>,
    /// The deck.
    pub deck: Deck,
    facing: DVec3,
    /// Where on the deck they stand, from its centre, m.
    spot: DVec3,
    wide: bool,
    group: u32,
    standing: f64,
    fallen: Option<u32>,
    /// The rail they hold, on a truck's bed or a crane's walkway facing along it.
    rail: Option<Rail>,
    /// The falls.
    pub falls: u32,
}

/// What a rider goes to do in a step.
#[derive(Clone, Debug)]
pub(crate) enum Look {
    /// Hold a posture.
    Holds(Orders),
    /// Take hold of the rail a hand has come to, and then hold the posture.
    Takes(Box<Posture>),
}

impl Rider {
    /// A worker standing on `deck` at `spot` from its centre, facing `facing` (a horizontal unit vector; side-on to
    /// a truck's motion with the feet 0.30 m apart when `wide`), in collision group `group`. Facing along
    /// a truck bed or a crane's walkway they hold on to a rail across it.
    ///
    /// # Errors
    ///
    /// A body the world refuses.
    pub fn new(
        world: &mut World,
        deck: Deck,
        spot: DVec3,
        facing: DVec3,
        wide: bool,
        group: u32,
    ) -> Result<Self, SiteError> {
        let person = spawn(world, &deck, spot, facing, wide, group)?;
        let pelvis = person.pelvis(world).ok_or(SiteError)?;
        let top = deck.top(world);
        let standing = pelvis.y - top;
        let along =
            matches!(deck.motion, Motion::Truck | Motion::TruckCalm | Motion::Sway) && facing.dot(DVec3::X).abs() > 0.9;
        let at = person.ankles(world).ok_or(SiteError)?;
        let rail = if along { Some(Rail::new(world, (deck.body, top), (at, facing), group)?) } else { None };
        Ok(Self { person, afar: None, deck, facing, spot, wide, group, standing, fallen: None, rail, falls: 0 })
    }

    /// Sets the drives for the next step.
    pub fn control(&mut self, world: &mut World) {
        let look = self.look(world);
        self.act(world, look);
    }

    /// The posture they balance in, their hands on the rail where there is one, and what it sets their drives to, from
    /// the world as the last step left it ([`super::walker::Walker::look`]).
    pub(crate) fn look(&mut self, world: &World) -> Look {
        if self.afar.is_some() {
            return Look::Holds(Posture::default().into());
        }
        let mut posture = self.person.balance_posture(world, self.facing);
        if let Some(rail) = self.rail.as_ref().filter(|_| self.fallen.is_none())
            && rail.reach(world, &mut self.person, (self.facing, self.deck.top(world)), &mut posture)
        {
            return Look::Takes(Box::new(posture));
        }
        Look::Holds(self.person.orders(world, posture))
    }

    /// Does what they looked to do.
    pub(crate) fn act(&mut self, world: &mut World, look: Look) {
        if self.afar.is_some() {
            return self.stand_afar(world);
        }
        let mut posture = match look {
            Look::Holds(orders) => return self.person.follow(world, orders),
            Look::Takes(posture) => posture,
        };
        let top = self.deck.top(world);
        if let Some(rail) = &mut self.rail {
            rail.take_hold(world, &mut self.person, (self.facing, top), &mut posture);
        }
        self.person.hold(world, &posture);
    }

    /// Whether the rider is down.
    #[must_use]
    pub fn is_down(&self) -> bool {
        self.fallen.is_some()
    }

    /// After a step: counts a fall, and replaces a rider who has lain 5 s with a fresh one on the deck moving with it.
    ///
    /// # Errors
    ///
    /// A replacement the world refuses.
    pub fn advance(&mut self, world: &mut World) -> Result<(), SiteError> {
        if self.afar.is_some() {
            return Ok(());
        }
        let pelvis = self.person.pelvis(world).unwrap_or(DVec3::ZERO);
        let down = pelvis.y - self.deck.top(world) < FALLEN * self.standing || !pelvis.is_finite();
        self.fallen = match self.fallen {
            None if down => {
                self.falls += 1;
                if let Some(rail) = &mut self.rail {
                    rail.let_go(world);
                }
                Some(0)
            }
            Some(n) if n >= LIE => {
                for s in Segment::ALL {
                    if let Some(b) = self.person.body(s) {
                        world.remove_body(b);
                    }
                }
                self.person = spawn(world, &self.deck, self.spot, self.facing, self.wide, self.group)?;
                None
            }
            Some(n) => Some(n + 1),
            None => None,
        };
        Ok(())
    }
}

/// The turn about the upright from +x to `facing`, level: back to front too, where the shortest arc has no axis of its
/// own.
pub(super) fn facing_turn(facing: DVec3) -> DQuat {
    DQuat::from_rotation_y(det::atan2(-facing.z, facing.x))
}

/// A person spawned standing on `deck` at `spot`, moving with it.
fn spawn(
    world: &mut World,
    deck: &Deck,
    spot: DVec3,
    facing: DVec3,
    wide: bool,
    group: u32,
) -> Result<Person, SiteError> {
    let standing = Layout::standing(Build::REFERENCE);
    let layout = if wide { standing.with_stance(Meters::new(0.30)) } else { standing };
    let centre = world.pose(deck.body).map_or(DVec3::ZERO, |p| p.position);
    let at = DVec3::new(centre.x + spot.x, deck.top(world), centre.z + spot.z);
    let turn = facing_turn(facing);
    let person = Person::spawn(world, layout, Pose::new(at, turn), DVec3::Y, group).map_err(|_| SiteError)?;
    if let (Some(pelvis), Some((v, _))) = (person.body(Segment::Pelvis), world.velocity(deck.body))
        && let Some(pose) = world.pose(pelvis)
    {
        let _ = world.teleport(pelvis, pose, v, DVec3::ZERO);
    }
    Ok(person)
}

#[cfg(test)]
mod tests {
    use kn_math::DVec3;
    use kn_physics::{Settings, World};

    use super::{Deck, Motion, Rider, TRUCK_ACCEL, TRUCK_TOP, truck};

    /// P2's riders on beds driven at ±3 m/s², facing forward and back, and at ±2 facing forward and side-on, through a
    /// whole trip out and back: nobody falls or steps.
    #[test]
    fn riders_stay_up_on_truck_beds() {
        for (motion, facing, wide) in [
            (Motion::Truck, DVec3::X, false),
            (Motion::Truck, DVec3::NEG_X, false),
            (Motion::TruckCalm, DVec3::X, false),
            (Motion::TruckCalm, DVec3::Z, true),
        ] {
            let mut world = World::new(Settings::default());
            let deck = Deck::new(&mut world, DVec3::ZERO, 1.0, motion).expect("deck");
            let mut rider = Rider::new(&mut world, deck, DVec3::ZERO, facing, wide, 5).expect("rider");
            for k in 0..(26 * 240_u64) {
                deck.drive(&mut world, crate::time_of(k, crate::DT_COUPLED));
                rider.control(&mut world);
                world.step();
                rider.advance(&mut world).expect("advanced");
            }
            eprintln!("{motion:?} facing {facing}: {} falls, {} steps", rider.falls, rider.person.steps_taken());
            assert!(rider.falls == 0 && rider.person.steps_taken() == 0, "{motion:?} {facing}");
        }
    }

    /// The truck reaches its top speed, comes to rest and goes the same way back, never past ±3 m/s².
    #[test]
    fn truck_profile() {
        let dt = 1.0 / 240.0;
        let (mut top, mut least, mut accel) = (0.0_f64, 0.0_f64, 0.0_f64);
        let mut last = truck(0.0, TRUCK_ACCEL);
        for k in 1..(48 * 240) {
            let v = truck(f64::from(k) * dt, TRUCK_ACCEL);
            top = top.max(v);
            least = least.min(v);
            accel = accel.max(((v - last) / dt).abs());
            last = v;
        }
        assert!((top - TRUCK_TOP).abs() < 1e-9 && (least + TRUCK_TOP).abs() < 1e-9, "{top} {least}");
        assert!(accel <= TRUCK_ACCEL + 1e-6, "{accel}");
        assert!(truck(10.0, TRUCK_ACCEL).abs() < 1e-9 && Motion::Sway.speed(0.0) == 0.0);
        let mut hardest = 0.0_f64;
        let mut last = 0.0;
        for k in 1..(40 * 240) {
            let v = Motion::Braking.speed(f64::from(k) * dt);
            hardest = hardest.min((v - last) / dt * v.signum());
            last = v;
        }
        assert!((hardest + 8.0).abs() < 1e-6, "{hardest}");
    }
}
