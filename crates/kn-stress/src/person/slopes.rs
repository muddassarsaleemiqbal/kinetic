//! Workers on slopes too steep to walk (`person-body-balance.md` §2.4; `docs/decisions.md` §1218): one slides down a smooth one sitting and gets up at its foot, others scramble
//! up on hands and feet, one of them over the top.

use kn_couple_person::scramble::Scramble;
use kn_couple_person::slide::Slide;
use kn_couple_person::{Person, Posture};
use kn_math::{DQuat, DVec3};
use kn_person::balance::fall::State;
use kn_person::body::{Build, Joint, Layout};
use kn_physics::{BodyDesc, Material, Pose, Shape, World};
use kn_units::{Meters, MetersPerSecond, Pascals, Radians};

use super::walker::SiteError;

/// How wide each is, m, and how thick.
const WIDE: f64 = 7.0;
const THICK: f64 = 1.0;
/// How much of the level there is before and after it, m.
const LEVEL: f64 = 8.0;
/// They have come to rest once they are slower than this, m/s, for so many steps.
const RESTS: f64 = 0.05;
const RESTED: u32 = 120;
/// The levels are firm ground that gives a little: its friction and stiffness, Pa (estimates: dry loam).
const FIRM: (f64, f64) = (0.7, 5e6);
/// How far before it their ankles are, m: their toes a hand from it.
const BEFORE: f64 = 0.30;
/// They stand for so many steps before they start.
const WAITS: u32 = 120;
/// And for so many before they try again: time to turn round.
const TURNS: u32 = 1200;

/// A slope between two levels, going up (or down) along `+x`.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Slope {
    /// Where it starts, on the ground.
    from: DVec3,
    /// Its rise over its run, down it less than nothing.
    rise: f64,
    /// How long it is, m level.
    far: f64,
}

impl Slope {
    /// How high the ground is at `x`.
    fn height(&self, x: f64) -> f64 {
        self.from.y + (x - self.from.x).clamp(0.0, self.far) * self.rise
    }

    /// Lays it into the world, of `friction`, and the levels before and after it, of firm ground.
    fn lay(&self, world: &mut World, friction: f64) -> Result<(), SiteError> {
        let rock = Material { friction, ..Material::CONCRETE };
        let firm = Material { friction: FIRM.0, youngs_modulus: Pascals::new(FIRM.1), ..Material::CONCRETE };
        let to = self.from + DVec3::new(self.far, self.far * self.rise, 0.0);
        let along = to - self.from;
        let normal = DVec3::Z.cross(along).normalize_or(DVec3::Y);
        let level = Shape::cuboid(DVec3::new(LEVEL, THICK, WIDE));
        let half = DVec3::new(0.5 * LEVEL, 0.5 * THICK, 0.0);
        let turned = DQuat::from_rotation_arc(DVec3::X, along.normalize_or(DVec3::X));
        for (shape, material, pose) in [
            (level, firm, Pose::at(self.from - half)),
            (level, firm, Pose::at(to + DVec3::new(half.x, -half.y, 0.0))),
            (
                Shape::cuboid(DVec3::new(along.length(), THICK, WIDE)),
                rock,
                Pose::new(self.from + along * 0.5 - normal * (0.5 * THICK), turned),
            ),
        ] {
            world.add_body(&BodyDesc::fixed(shape, material, pose)).map_err(|_| SiteError)?;
        }
        Ok(())
    }
}

/// What a worker on a slope does.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum OnSlope {
    /// Stands before it, for so many steps yet.
    Waits(u32),
    /// Slides down it, at rest for so many steps.
    Slides(Slide, u32),
    /// Scrambles up it.
    Scrambles(Box<Scramble>),
    /// Gets up from it, or stands.
    Up,
}

/// A worker and their slope.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Sloper {
    /// The body.
    pub person: Person,
    /// The slope.
    pub slope: Slope,
    /// What they do.
    pub does: OnSlope,
    /// The fastest they have slid, m/s.
    fastest: f64,
}

impl Sloper {
    /// A worker in collision group `group` before a slope `steep` and of `friction` that starts at `from` and is `far` m long, seen from above: up it if it rises, on it
    /// and down it if it falls.
    ///
    /// # Errors
    ///
    /// A body the world refuses.
    pub fn new(
        world: &mut World,
        from: DVec3,
        (steep, far, friction): (Radians, Meters, f64),
        group: u32,
    ) -> Result<Self, SiteError> {
        let slope = Slope { from, rise: kn_math::det::tan(steep.value()), far: far.value() };
        slope.lay(world, friction)?;
        let layout = Layout::standing(Build::REFERENCE);
        let (at, normal) = if slope.rise < 0.0 {
            // On it already, a pace from its top.
            let x = from.x + 0.6;
            (DVec3::new(x, slope.height(x), from.z), DVec3::new(-slope.rise, 1.0, 0.0).normalize_or(DVec3::Y))
        } else {
            (from - DVec3::X * BEFORE, DVec3::Y)
        };
        let person = Person::spawn(world, layout, Pose::at(at), normal, group).map_err(|_| SiteError)?;
        Ok(Self { person, slope, does: OnSlope::Waits(WAITS), fastest: 0.0 })
    }

    /// How high the worker's feet are over where the slope starts, how fast they go, and the fastest they have slid.
    #[must_use]
    pub fn read(&self, world: &World) -> (Meters, MetersPerSecond, MetersPerSecond) {
        let feet = self.person.ankles(world).map_or(0.0, |a| a.y - self.lift() - self.slope.from.y);
        let v = self.person.centre_of_mass(world).1.length();
        (Meters::new(feet), MetersPerSecond::new(v), MetersPerSecond::new(self.fastest))
    }

    /// The ankles over the soles, m.
    fn lift(&self) -> f64 {
        self.person.layout().joint(Joint::AnkleLeft).map_or(0.0, |j| j.anchor.y)
    }

    /// Before the world's step: the drives for what they do.
    pub fn control(&mut self, world: &mut World) {
        let slope = self.slope;
        let ground = move |x: f64, _: f64| slope.height(x);
        self.goes_on(world, &ground);
        let posture = match &mut self.does {
            OnSlope::Slides(slide, _) => {
                let (com, v) = self.person.centre_of_mass(world);
                self.fastest = self.fastest.max(v.length());
                let on = com.x < slope.from.x + slope.far;
                let steep = if on { -kn_math::det::atan(slope.rise) } else { 0.0 };
                self.person.sliding_posture(world, slide, (steep, DVec3::X))
            }
            OnSlope::Scrambles(s) => self.person.scrambling_posture(world, s, &ground),
            OnSlope::Waits(_) if slope.rise < 0.0 => Posture::default(),
            OnSlope::Waits(_) | OnSlope::Up => self.person.balance_posture(world, DVec3::X),
        };
        self.person.hold(world, &posture);
    }

    /// Goes on to what comes next, when it is time.
    fn goes_on(&mut self, world: &World, ground: &impl Fn(f64, f64) -> f64) {
        let down = self.slope.rise < 0.0;
        match &mut self.does {
            // Nobody stands on what does not hold them: down it goes at once.
            OnSlope::Waits(_) if down => self.does = OnSlope::Slides(Slide::default(), 0),
            OnSlope::Waits(0) => {
                if let Some(s) = self.person.scramble(world, DVec3::X, ground) {
                    self.does = OnSlope::Scrambles(Box::new(s));
                }
            }
            OnSlope::Waits(k) => *k -= 1,
            OnSlope::Slides(slide, k) => {
                let slow = slide.sat >= 1.0 && self.person.centre_of_mass(world).1.length() < RESTS;
                *k = if slow { *k + 1 } else { 0 };
                if *k > RESTED {
                    self.person.gets_up_again();
                    self.does = OnSlope::Up;
                }
            }
            OnSlope::Scrambles(s) => {
                if self.person.is_over(s, ground) || self.person.has_tipped(world, s) {
                    self.person.gets_up_again();
                    self.does = OnSlope::Up;
                }
            }
            // Fallen back from the edge, they try again once they stand and have turned to it.
            OnSlope::Up if !down => {
                let short = self.person.ankles(world).is_some_and(|a| a.x < self.slope.from.x + self.slope.far);
                if short && self.person.fall_state() == State::Standing {
                    self.does = OnSlope::Waits(TURNS);
                }
            }
            OnSlope::Up => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{OnSlope, State};
    use crate::person::PersonBench;

    /// The first slides down and stands up, the second comes over the top and stands up, the third is still on the way up the steepest.
    #[test]
    fn they_slide_down_scramble_up_and_get_up() {
        let mut site = PersonBench::Slopes.build(false).unwrap();
        let mut stood = [None; 3];
        let mut frames = 0;
        // Getting up may take more than one try.
        while stood[..2].contains(&None) && frames < 90 * 60 {
            let _ = site.frame();
            frames += 1;
            for (at, s) in stood.iter_mut().zip(site.slopers()) {
                let feet = s.read(site.world()).0.value();
                let there = feet < -4.0 || feet > 0.5;
                if at.is_none() && there && s.does == OnSlope::Up && s.person.fall_state() == State::Standing {
                    *at = Some(feet);
                }
            }
        }
        let all: Vec<_> = site.slopers().map(|s| (s.does.clone(), s.read(site.world()))).collect();
        let [Some(low), Some(high), None] = stood else { panic!("{stood:?} {all:?}") };
        assert!((low + 5.08).abs() < 0.15 && (high - 0.65).abs() < 0.15, "stood at {low} and {high} m");
        assert!(all[0].1.2.value() > 4.0, "slid at {:?}", all[0].1.2);
        let risen = f64::from(frames) / 60.0 * 0.03;
        assert!(matches!(all[2].0, OnSlope::Scrambles(_)) && all[2].1.0.value() > risen, "{:?} after {frames}", all[2]);
    }

    /// Saved four seconds in, one sliding and two on hands and feet, all go on bit for bit.
    #[test]
    fn they_go_on_bit_for_bit_from_a_save() {
        let bench = || PersonBench::Slopes.build(false).unwrap();
        let r = crate::save::go_on(bench(), bench(), 240, 60).unwrap();
        assert_eq!(r.after[0], r.after[1], "{r:?}");
    }
}
