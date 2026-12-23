//! Bench 2's aeroplane in a dive (`docs/catalogue/aero.md`, wing): AW5's light single goes faster by a metre a second each second until its pilot has what they
//! came for, with its wing as it was built, with the skin round its spar come loose, or with that and rain water standing in its trailing edge.
//!
//! Nothing here knows the words divergence and flutter. The wing bends and twists by its spar under its strips' own lift ([`kn_aero_surface::flex`]). Sound, it
//! is quiet as fast as the aeroplane goes. With a fifth of its stiffness in twisting left the lift ahead of its spar twists it, the twist lifts it, and past some speed the
//! one runs away with the other: it is wrung off without a swing to warn of it. With water behind its spar its rise and its twist feed one another, and it swings harder with
//! each second until a half breaks off. What is left rolls over into the ground.

use kn_aero_surface::Spar;
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyId, Pose, World};

use super::aircraft::Aircraft;
use super::airframe::{Parts, SPAR, WING};
use super::boat::GRAVITY;
use super::pilot::{Course, Pilot, Sortie};
use super::ridge::Ridge;
use super::seen::Seen;

/// The height it starts at, m, the speed it starts and ends its dive at and how much faster it goes each second, m/s.
const HIGH: f64 = 1_800.0;
const SPEEDS: [f64; 2] = [55.0, 90.0];
const FASTER: f64 = 1.0;
/// What is left of its stiffness in twisting with its skin loose, and half loose.
const LOOSE: [f64; 2] = [0.2, 0.3];
/// The rain water behind its spar, kg a metre, and where it stands, a share of the chord.
const WATER: (f64, f64) = (3.0, 0.85);

/// What has become of its wing.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Wing {
    /// As it was built.
    #[default]
    Sound,
    /// The skin round its spar has come loose.
    Loose,
    /// Half as loose, its drain holes blocked and rain water standing in its trailing edge.
    Wet,
}

impl Wing {
    /// Its spar.
    fn spar(self) -> Spar {
        let (sound, chord) = (SPAR.0, WING.1);
        let ((water, stands), [loose, half]) = (WATER, LOOSE);
        let mass = sound.mass + water;
        match self {
            Self::Sound => sound,
            Self::Loose => Spar { twists: loose * sound.twists, ..sound },
            Self::Wet => Spar {
                mass,
                heavy: (sound.mass * sound.heavy + water * stands) / mass,
                inertia: sound.inertia + water * ((stands - sound.axis) * chord).powi(2),
                twists: half * sound.twists,
                ..sound
            },
        }
    }

    /// The next one to try.
    const fn next(self) -> Self {
        match self {
            Self::Sound => Self::Loose,
            Self::Loose => Self::Wet,
            Self::Wet => Self::Sound,
        }
    }
}

/// How it flies.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Diving {
    /// Its airspeed, m/s, and its height, m.
    pub speed: f64,
    /// Its height.
    pub height: f64,
    /// Each half's tip's rise, m, and twist, rad, the starboard one first.
    pub tips: [(f64, f64); 2],
    /// The most either tip's twist swung from the one side to the other over the last half second, rad.
    pub swings: f64,
    /// Which halves have come off.
    pub off: [bool; 2],
}

/// The bench.
pub struct Dive {
    /// What has become of its wing.
    pub wing: Wing,
    world: World,
    craft: Option<Aircraft>,
    ridge: Ridge,
    now: f64,
    /// The least and the most of a tip's twist in this half second, and how far apart they were in the last.
    twist: [f64; 2],
    swung: f64,
}

impl Default for Dive {
    fn default() -> Self {
        Self::new(Wing::Sound)
    }
}

impl Dive {
    /// The aeroplane flying level at 55 m/s, its wing as `wing` says.
    #[must_use]
    pub fn new(wing: Wing) -> Self {
        let mut world =
            World::new(kn_physics::Settings { gravity: DVec3::Y * -GRAVITY, ..kn_physics::Settings::default() });
        let far = Ridge { origin: DVec3::X * 1.0e5, wind: DVec3::ZERO };
        let ridge = Ridge { origin: DVec3::new(1.0e5, -far.ground(0.0), 0.0), ..far };
        let at = DVec3::Y * HIGH;
        let pilot = Pilot::new(Sortie::Dive { course: Course { at, along: DVec3::X }, speed: SPEEDS[0] });
        let pose = Pose::new(at, DQuat::from_rotation_z(0.03));
        let parts = Parts::add(&mut world, pose, DVec3::X * SPEEDS[0], 1);
        let mut craft = parts.map(|parts| Aircraft::new(&world, parts, pilot));
        if let Some(craft) = &mut craft {
            craft.aero.weaken(0, wing.spar());
        }
        Self { wing, world, craft, ridge, now: 0.0, twist: [0.0; 2], swung: 0.0 }
    }

    /// The bench's one act: from the top again, with the next wing.
    pub fn act(&mut self) {
        *self = Self::new(self.wing.next());
    }

    /// One 60 fps frame.
    pub fn frame(&mut self) {
        for _ in 0..4 {
            self.step();
        }
    }

    /// One step.
    fn step(&mut self) {
        let dt = self.world.settings().step.value();
        if let Some(craft) = &mut self.craft {
            if let Sortie::Dive { speed, .. } = &mut craft.pilot.sortie {
                *speed = kn_math::det::clamp(SPEEDS[0] + FASTER * self.now, SPEEDS[0], SPEEDS[1]);
            }
            craft.fly(&mut self.world, (self.now, &self.ridge), &[], false);
            let twist = craft.aero.bent(0).map_or(0.0, |f| f.twists()[0].value());
            self.twist = [self.twist[0].min(twist), self.twist[1].max(twist)];
            let half = |t: f64| (2.0 * t).floor();
            if half(self.now + dt) > half(self.now) {
                (self.swung, self.twist) = (self.twist[1] - self.twist[0], [twist; 2]);
            }
        }
        self.world.step();
        self.now += dt;
    }

    /// The world.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// Its airframe.
    #[must_use]
    pub fn airframe(&self) -> Option<BodyId> {
        self.craft.as_ref().map(Aircraft::body)
    }

    /// Where it is.
    #[must_use]
    pub fn place(&self) -> Option<DVec3> {
        self.world.pose(self.airframe()?).map(|p| p.position)
    }

    /// Its propeller, its wing and its wheels, to draw.
    #[must_use]
    pub fn seen(&self) -> Seen {
        let mut out = Seen::default();
        if let Some(craft) = &self.craft {
            craft.show(&self.world, &mut out);
            out.plates.extend(craft.on_wing(&self.world).0);
        }
        out
    }

    /// Whether `body` is a surface on its wing, which [`Dive::seen`] shows where the wing's bending takes it.
    #[must_use]
    pub fn on_wing(&self, body: BodyId) -> bool {
        self.craft.as_ref().is_some_and(|c| c.on_wing(&self.world).1.contains(&Some(body)))
    }

    /// How it flies.
    #[must_use]
    pub fn diving(&self) -> Option<Diving> {
        let craft = self.craft.as_ref()?;
        let (pose, (v, _)) = (self.world.pose(craft.body())?, self.world.velocity(craft.body())?);
        let flex = craft.aero.bent(0)?;
        let ([a, b], [c, d]) = (flex.rises().map(|r| r.value()), flex.twists().map(|t| t.value()));
        Some(Diving {
            speed: v.length(),
            height: pose.position.y - self.ridge.ground(pose.position.x),
            tips: [(a, c), (b, d)],
            swings: self.swung,
            off: craft.broken(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Each second of a dive.
    fn dives(wing: Wing) -> Vec<Diving> {
        let mut dive = Dive::new(wing);
        let mut out = Vec::new();
        for k in 0..45 * 60 {
            dive.frame();
            if k % 60 == 59 {
                out.push(dive.diving().unwrap());
            }
        }
        out
    }

    /// Sound, its tips stand some centimetres up under the wing's lift and stay quiet to 77 m/s, its book's never-exceed speed. A loose skin lets it be wrung off,
    /// with hardly a swing; with water in it, it swings 5° and more before it goes.
    #[test]
    fn a_loose_skin_costs_it_its_wing() {
        let [sound, loose, wet] = [Wing::Sound, Wing::Loose, Wing::Wet].map(dives);
        let last = sound.last().unwrap();
        println!("{last:?}");
        assert!(last.speed > 77.0 && last.off == [false; 2] && sound.iter().skip(2).all(|d| d.swings < 1e-3));
        assert!(sound.iter().all(|d| (0.02..0.12).contains(&d.tips[0].0)));
        let gone = |dives: &[Diving]| {
            let at = dives.iter().position(|d| d.off != [false; 2]).unwrap();
            println!("{:?}\n  {:?}", dives[at - 1], dives[at]);
            (dives[at], dives[..at].iter().skip(2).map(|d| d.swings).fold(0.0, f64::max))
        };
        let ((a, still), (b, swings)) = (gone(&loose), gone(&wet));
        assert!((60.0..70.0).contains(&a.speed) && still < 0.05, "{still}");
        assert!((58.0..66.0).contains(&b.speed) && swings > 0.05, "{swings}");
        assert!([&loose, &wet].iter().all(|d| d.last().unwrap().height < 0.8 * last.height));
    }
}
