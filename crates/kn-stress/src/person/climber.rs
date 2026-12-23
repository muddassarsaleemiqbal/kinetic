//! A worker climbing a vertical ladder (PER-12's): standing at its foot, reaching for the fifth rung a second, taking
//! hold and climbing three points at a time by `kn-couple-person`'s climb; at the top they hold on.

use kn_couple_person::Person;
use kn_couple_person::climb::{Climbing, Ladder};
use kn_math::{DQuat, DVec3};
use kn_person::body::{Build, Layout};
use kn_person::interact::climb::Conditions;
use kn_physics::{BodyDesc, Material, Pose, Shape, World};
use kn_units::{Meters, Newtons};

use super::walker::SiteError;

/// The rungs' pitch, m (PER-12's 280 mm), their radius, and their count: rung 14 at 3.93 m, five more for the
/// hands.
const PITCH: f64 = 0.28;
const RADIUS: f64 = 0.015;
const RUNGS: u32 = 20;
/// How far behind the rungs' line the person stands, m (§447's estimate).
const STAND_BACK: f64 = 0.2;
/// Steps reaching for the ladder before taking hold: 1 s.
const REACH: u32 = 240;

/// A climber and their ladder.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Climber {
    /// The body.
    pub person: Person,
    ladder: Ladder,
    /// The climb, once hold is taken.
    pub climbing: Option<Climbing>,
    /// Whether the rungs are wet (icy).
    pub wet: bool,
    reached: u32,
    group: u32,
    /// A rung that has given way, until every hand and foot is off it.
    broken: Option<u32>,
}

impl Climber {
    /// A worker standing at `at` (the ground point between the ankles) facing a ladder along +x, in collision group
    /// `group`; the rungs wet when `wet`.
    ///
    /// # Errors
    ///
    /// A body the world refuses.
    pub fn new(world: &mut World, at: DVec3, wet: bool, group: u32) -> Result<Self, SiteError> {
        let layout = Layout::standing(Build::REFERENCE);
        let (length, _) = layout.sole();
        let ahead = 0.6 * (length.value() - layout.heel_behind_ankle().value());
        let person = Person::spawn(world, layout, Pose::at(at), DVec3::Y, group).map_err(|_| SiteError)?;
        let shape = Shape::Capsule { half_length: Meters::new(0.2), radius: Meters::new(RADIUS) };
        let material = Material { friction: 0.6, ..Material::STEEL };
        let rotation = DQuat::from_rotation_y(core::f64::consts::FRAC_PI_2);
        let bottom = at + DVec3::new(ahead + STAND_BACK, RADIUS, 0.0);
        let mut rungs = Vec::new();
        for k in 0..RUNGS {
            let p = bottom + DVec3::Y * (PITCH * f64::from(k));
            let rung = world
                .add_body(&BodyDesc::fixed(shape, material, Pose { position: p, rotation }))
                .map_err(|_| SiteError)?;
            world.set_group(rung, group);
            rungs.push(rung);
        }
        let ladder = Ladder { rungs, bottom, toward: DVec3::X, pitch: Meters::new(PITCH), radius: Meters::new(RADIUS) };
        Ok(Self { person, ladder, climbing: None, wet, reached: 0, group, broken: None })
    }

    /// Sets the drives for the next step: reaching for the ladder, then climbing. One knocked off it lies, and climbs no more.
    pub fn control(&mut self, world: &mut World) {
        if self.climbing.is_none() && self.reached >= REACH {
            let weight = Newtons::new(self.person.layout().build.mass().value() * kn_person::balance::lipm::G);
            let conditions =
                Conditions { weight, wet: if self.wet { 1.0 } else { 0.0 }, gust: Newtons::new(0.0), assist: false };
            self.climbing = self.person.grip_ladder(world, self.ladder.clone(), conditions).ok();
        }
        let posture = match &mut self.climbing {
            Some(c) => self.person.climbing_posture(world, c),
            None => {
                self.reached += 1;
                let mut posture = self.person.standing_posture(world, DVec3::X);
                self.person.reach_for_ladder(world, &self.ladder, &mut posture);
                posture
            }
        };
        self.person.hold(world, &posture);
        self.drops(world);
    }

    /// Breaks the rung that a hand holds alone, or both if they are on one; whether there was one.
    pub fn break_rung(&mut self) -> bool {
        let Some(climb) = self.climbing.as_mut() else { return false };
        let [one, _, other, _] = climb.law.holds;
        // The higher of the two: the other hand is under it, if not on it.
        let Some(rung) = one.max(other) else { return false };
        climb.break_rung(rung);
        self.broken = Some(rung);
        true
    }

    /// A broken rung, let go of, falls.
    fn drops(&mut self, world: &mut World) {
        let Some((rung, climb)) = self.broken.take().zip(self.climbing.as_mut()) else { return };
        let Some(slot) = usize::try_from(rung).ok().and_then(|k| climb.ladder.rungs.get_mut(k)) else { return };
        let parts = world.pose(*slot).zip(world.shape(*slot)).zip(world.material(*slot));
        let Some(((pose, shape), material)) = parts else { return };
        if let Ok(loose) = world.add_body(&BodyDesc::dynamic(shape, material, pose)) {
            world.remove_body(*slot);
            world.set_group(loose, self.group);
            *slot = loose;
        }
    }

    /// The rung the feet stand on, if climbing.
    #[must_use]
    pub fn rung(&self) -> Option<u32> {
        self.climbing.as_ref().and_then(|c| c.law.feet())
    }

    /// The limbs holding rows.
    #[must_use]
    pub fn holding(&self) -> usize {
        self.climbing.as_ref().map_or(0, Climbing::holding)
    }
}
