//! The crash rig (`damage-wear.md` §8.2, bench 2): one of DW2's cars, 1500 kg with its crush zones, glass, radiator,
//! starter cable and bonnet cage, driven unbraked into a rigid wall at a chosen speed, 15 to 90 km/h. Its front zone
//! folds against the wall as in DW2 (a crash box, then a rail, then the stop); past 0.15 m the radiator is holed, past
//! 0.35 m the cable is pinched to earth and its fuse blows, past 0.5 m a twentieth of each further joule strikes the
//! laminated windscreen; a twentieth of the crush work dents the bonnet. Its front has two such rails side by side, and it stands on its
//! wheels.
//!
//! In the wall's place there can be a post of 0.3 m ([`Against`], [`kn_couple_impact::Nose`]): in the car's middle, where it bends the bumper in as
//! far as the engine; before its right rail, where that one alone folds and the car turns round it; or outside the rail, where little holds it
//! until it reaches the wheel.

use core::f64::consts::PI;

use kn_couple_impact::Post;
use kn_impact::Pane;
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyId, Pose, Settings, World};
use kn_units::Seconds;

use super::crew::{Crew, GRAVITY, PER_FRAME, STEPS, Step};
use super::pileup::{HALF, PileUp, RAILS, TIP};
use super::yard::{Part, YardPart};

/// The gap between the car's nose and the wall when the rig starts, m.
const GAP: f64 = 2.0;
/// The post's radius and height, m, and where the car's rails come out of its body, m from its middle.
const POST: (f64, f64) = (0.15, 2.2);
const BODY: f64 = 2.1;
/// Where the drawn parts of its front start.
const FRONT_ID: usize = 60;

/// What it is driven into.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Against {
    /// A wall across its whole front.
    #[default]
    Wall,
    /// A post in its middle.
    Middle,
    /// A post before its right rail.
    Rail,
    /// A post outside its right rail.
    Corner,
}

impl Against {
    /// The next of them, and round.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Wall => Self::Middle,
            Self::Middle => Self::Rail,
            Self::Rail => Self::Corner,
            Self::Corner => Self::Wall,
        }
    }

    /// How far to the right of the car's middle its post stands, m.
    const fn post(self) -> Option<f64> {
        match self {
            Self::Wall => None,
            Self::Middle => Some(0.0),
            Self::Rail => Some(0.9 * RAILS),
            Self::Corner => Some(0.7),
        }
    }
}

/// What the rig's readouts show.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Impact {
    /// The car's speed now, km/h.
    pub speed: f64,
    /// How far its front has folded, m.
    pub crushed: f64,
    /// The work its front's tubes took folding, kJ.
    pub work: f64,
    /// Whether the front folded to its stop.
    pub bottomed: bool,
    /// Whether the radiator is holed.
    pub radiator: bool,
    /// Whether the starter cable's fuse has blown.
    pub fuse: bool,
    /// Whether its headlamp still burns: its lead breaks once it is drawn out an eighth of a metre.
    pub lit: bool,
    /// The laminated windscreen.
    pub windscreen: Pane,
    /// Side windows diced.
    pub sides: usize,
    /// The bonnet's deepest dent, mm.
    pub dent: f64,
    /// How far the crash has turned it, degrees, to its right.
    pub turned: f64,
}

/// The crash rig.
pub struct CrashRig {
    world: World,
    car: PileUp,
    steps: u64,
    /// The speed it was driven in at, km/h.
    pub speed: f64,
    /// What it was driven into.
    pub against: Against,
}

impl CrashRig {
    /// The car `GAP` short of the wall at `speed`, km/h.
    #[must_use]
    pub fn new(speed: f64) -> Self {
        Self::into(speed, Against::Wall)
    }

    /// The car `GAP` short of what it is driven `against` at `speed`, km/h.
    #[must_use]
    pub fn into(speed: f64, against: Against) -> Self {
        let mut world = World::new(Settings { gravity: DVec3::Y * -GRAVITY, ..Settings::default() });
        let post = against.post().map(|z| Post { at: DVec3::new(TIP + GAP + POST.0, 2.0, z), radius: POST.0 });
        let car = PileUp::single(&mut world, speed / 3.6, GAP, post);
        Self { world, car, steps: 0, speed, against }
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// Where the car is; `None` if it could not be built.
    #[must_use]
    pub fn car(&self) -> Option<Pose> {
        self.world.pose(self.car.first()?.body)
    }

    /// The car's body; `None` if it could not be built.
    #[must_use]
    pub fn body(&self) -> Option<BodyId> {
        self.car.first().map(|s| s.body)
    }

    /// How far along the car's way the wall's face stands, m.
    #[must_use]
    pub const fn wall(&self) -> f64 {
        TIP + GAP
    }

    /// One 60 fps frame: its four steps.
    pub fn frame(&mut self) {
        for _ in 0..PER_FRAME {
            let now = Seconds::new(crate::time_of(self.steps, 1.0 / f64::from(STEPS)));
            let step = Step { number: self.steps, now };
            let _ = self.car.load(&mut self.world, &step);
            self.world.step();
            self.car.settle(&self.world, &step);
            self.steps += 1;
        }
    }

    /// What the readouts show; `None` if the car could not be built.
    #[must_use]
    pub fn impact(&self) -> Option<Impact> {
        let s = self.car.first()?;
        let speed = self.world.velocity(s.body).map_or(0.0, |(v, _)| v.x * 3.6);
        Some(Impact {
            speed,
            crushed: s.crushed,
            work: s.work / 1e3,
            bottomed: s.bottomed,
            radiator: s.radiator,
            fuse: s.fuse,
            lit: s.lit,
            windscreen: s.windscreen,
            sides: s.sides,
            dent: s.dent * 1e3,
            turned: self.car().map_or(0.0, |p| {
                let ahead = p.rotation * DVec3::X;
                libm::atan2(ahead.z, ahead.x).to_degrees()
            }),
        })
    }
    /// The post, if it is one, standing on a road at `road`, with ids from `id` on.
    pub(super) fn post(&self, id: usize, road: f64) -> Option<YardPart> {
        let z = self.against.post()?;
        let (radius, tall) = POST;
        let size = DVec3::new(tall, 2.0 * radius, 2.0 * radius);
        let at = DVec3::new(TIP + GAP + radius, road + 0.5 * tall, z);
        let pose = Pose::new(at, DQuat::from_rotation_z(0.5 * PI));
        Some(YardPart { id, part: Part::Wall, round: true, size, pose })
    }

    /// The car's front as it is now, to draw: its two rails as long as they still are, and its bumper, straight or bent round the post.
    pub(super) fn front(&self) -> Vec<YardPart> {
        let (Some(car), Some(struck)) = (self.car(), self.car.first()) else { return Vec::new() };
        let (low, met, d) = (-0.35, self.car.met(), struck.crushed);
        // How far back each rail's end is, and the bumper's bend.
        let (near, bend) = met.map_or((d, 0.0), |s| if s.abs() < 0.8 * RAILS { (0.0, d) } else { (d, 0.0) });
        let ends = [-RAILS, RAILS].map(|z| {
            let own = met.is_none_or(|s| s.abs() < 0.8 * RAILS || s * z > 0.0) && met.is_none_or(|s| s.abs() <= RAILS);
            DVec3::new(TIP - if own { near } else { 0.0 }, low, z)
        });
        let mut line = vec![ends[0] - DVec3::Z * (HALF - RAILS), ends[0], ends[1], ends[1] + DVec3::Z * (HALF - RAILS)];
        match met {
            Some(s) if bend > 0.0 => {
                // It lies against the post for two thirds of its width.
                let half = (0.67 * POST.0).min(0.5 * bend);
                line.splice(2..2, [s - half, s + half].map(|z| DVec3::new(TIP - bend, low, z)));
            }
            Some(s) if s.abs() > RAILS => {
                let k = if s > 0.0 { 3 } else { 0 };
                if let Some(end) = line.get_mut(k) {
                    // Its end hangs back from the rail as far as the post has come in.
                    let across = (HALF - RAILS) * libm::cos((d / (HALF - RAILS)).min(1.4));
                    *end = DVec3::new(TIP - d.min(HALF - RAILS), low, s.signum() * (RAILS + across));
                }
            }
            _ => {}
        }
        let mut out = Vec::new();
        let mut bar = |a: DVec3, b: DVec3, size: [f64; 2]| {
            let along = b - a;
            let long = along.length();
            if long > 0.02 {
                let turn = DQuat::from_rotation_arc(DVec3::X, along / long);
                let pose = Pose::new(car.position + car.rotation * (a + along * 0.5), car.rotation * turn);
                let size = DVec3::new(long, size[0], size[1]);
                out.push(YardPart { id: FRONT_ID + out.len(), part: Part::Case, round: false, size, pose });
            }
        };
        for end in ends {
            // From inside the body, so that no face of the two lies in one plane.
            bar(DVec3::new(BODY - 0.05, end.y, end.z), end - DVec3::X * 0.03, [0.10, 0.09]);
        }
        for pair in line.windows(2) {
            if let [a, b] = pair {
                bar(*a, *b, [0.14, 0.06]);
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The car after three seconds.
    fn after(speed: f64, against: Against) -> (CrashRig, Impact) {
        let mut rig = CrashRig::into(speed, against);
        (0..180).for_each(|_| rig.frame());
        let got = rig.impact().unwrap();
        println!("{against:?} {speed}: {got:.2?}");
        (rig, got)
    }

    /// At 50 km/h its two rails stop it against a wall in 0.45 m, square, short of their end. A post in its middle bends the bumper in to the
    /// engine, which stops it dead; one before a rail folds that rail and turns the car round it; one outside the rail goes past it, to the
    /// wheel, and leaves its radiator whole.
    #[test]
    fn a_post_is_worse_than_a_wall() {
        let (_, wall) = after(50.0, Against::Wall);
        assert!(!wall.bottomed && (0.4..0.6).contains(&wall.crushed) && wall.turned.abs() < 1e-6, "{wall:?}");
        let (_, middle) = after(50.0, Against::Middle);
        assert!(middle.bottomed && (0.59..0.62).contains(&middle.crushed) && middle.turned.abs() < 1e-6, "{middle:?}");
        let (_, rail) = after(50.0, Against::Rail);
        assert!(rail.crushed > 1.1 * wall.crushed && rail.turned > 5.0 && rail.radiator, "{rail:?}");
        let (rig, corner) = after(50.0, Against::Corner);
        assert!(corner.turned > 5.0 && !corner.radiator && corner.work < 0.8 * middle.work, "{corner:?}");
        // It stays on the flat it stands on.
        let car = rig.car().unwrap();
        assert!((car.position.y - 2.0).abs() < 1e-3 && (car.rotation * DVec3::Y).y > 0.999_99, "{car:?}");
        let parts = rig.parts();
        let mut ids: Vec<usize> = parts.iter().map(|p| p.id).collect();
        ids.sort_unstable();
        ids.dedup();
        assert_eq!(ids.len(), parts.len());
    }
}
