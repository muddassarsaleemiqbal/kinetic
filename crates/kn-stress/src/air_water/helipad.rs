//! The helicopter bench (`air-water.md` §8.2, bench 2): [`super::light`]'s helicopter down its lanes, a hover near
//! the ground and one clear of it, a straight descent into its own wake and the way out, an engine failure, a push-over
//! that bumps its mast off, a post its blades break on, and a cruise in an icing cloud.
//!
//! The last lane is a field of dry, loose silt ([`field`]): the helicopter settles into the dust its own wash raises.
//!
//! A hand does one thing on each lane ([`Helipad::act`]): on the hovers it moves the helicopter between near the ground
//! and clear of it, on the descent it flies ahead out of the ring, on the next it stops the engine, then it pushes over,
//! flies on into the post, in the cloud it switches the blades' heaters, over the barge it lands on her deck and lifts off again,
//! and over the dry field it climbs out of its dust.

mod field;

use kn_dust::Cloud;
use kn_math::{DQuat, DVec3, det};
use kn_physics::{Pose, World};

use super::fleet::{PER_FRAME, STEPS};
use field::DryField;

use super::light::{LightHelicopter, Phase, Reading, SPEED, airframe};
use super::seen::{Sweep, along, tips, whole};

/// The bench's lanes.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Lane {
    /// Hovering near the ground, then clear of it.
    #[default]
    Hover,
    /// Sinking straight down into its own wake.
    Descent,
    /// Cruising at 150 m until its engine stops.
    EngineOut,
    /// Cruising at 150 m until its pilot pushes over.
    PushOver,
    /// Hovering short of a post.
    Post,
    /// Cruising at 150 m in an icing cloud, its blades' heaters off.
    Icing,
    /// Hovering over the deck of a barge that lies in a swell.
    Deck,
    /// Hovering over a field of dry, loose silt, whose dust its wash raises.
    Dusty,
}

impl Lane {
    /// The next lane, back to the first after the last.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Hover => Self::Descent,
            Self::Descent => Self::EngineOut,
            Self::EngineOut => Self::PushOver,
            Self::PushOver => Self::Post,
            Self::Post => Self::Icing,
            Self::Icing => Self::Deck,
            Self::Deck => Self::Dusty,
            Self::Dusty => Self::Hover,
        }
    }
}

/// The heights the hover lane holds, m: the skids 1 m up, the hub 0.94 radii above the ground, and clear of it.
const HOVERS: [f64; 2] = [1.0, 30.0];
/// The heights it holds over the dry field, m: just off it, and up out of its dust.
const DUSTY: [f64; 2] = [1.0, 12.0];
/// The rate the descent sinks at and the speed ahead it flies out at, m/s.
const SINK: (f64, f64) = (7.0, 12.0);

/// The height it waits over the deck at, m, and how fast it comes down on it, m/s.
const DECK: (f64, f64) = (5.0, 0.6);

/// The post's place on the last lane, m ahead and to starboard, and the height, m, and speed, m/s, it is flown into at.
const POST: ((f64, f64), (f64, f64)) = ((8.0, 1.0), (6.0, 3.0));

/// The helicopter on its lane.
pub struct Helipad {
    /// The lane.
    pub lane: Lane,
    craft: Option<LightHelicopter>,
    /// Whether the lane's one act has been done.
    acted: bool,
    /// Where each rotor's first blade pointed a step before now ([`tips`]).
    swept: [Option<DVec3>; 2],
    field: Option<DryField>,
}

/// What the bench's readouts show.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Instruments {
    /// The helicopter's motion, rotor and power.
    pub reading: Reading,
    /// The main rotor's thrust, N.
    pub thrust: f64,
    /// The mean induced inflow through the disc, m/s.
    pub inflow: f64,
    /// The first blade's flap from the shaft's normal plane, rad.
    pub flap: f64,
    /// The swashplate: collective, and its tilt fore-and-aft and sideways, rad.
    pub swashplate: [f64; 3],
    /// What the pilot's hands hold against the blades: up on the collective lever, and on the stick, N.
    pub hands: [f64; 2],
    /// What the pilot is doing.
    pub phase: Phase,
    /// How many blows its blades have struck, and whether its mast has broken.
    pub damage: (usize, bool),
    /// In the icing cloud: the ice on the main rotor's blades, kg, what the rotors have thrown off, kg, the sideways
    /// pull on the hub, N, and whether the heaters are on.
    pub ice: Option<(f64, f64, f64, bool)>,
}

impl Helipad {
    /// The helicopter at the start of `lane`.
    #[must_use]
    pub fn new(lane: Lane) -> Self {
        let craft = match lane {
            Lane::Hover => LightHelicopter::new(HOVERS[0], 0.0),
            Lane::Descent => LightHelicopter::new(300.0, 0.0),
            Lane::EngineOut | Lane::PushOver | Lane::Icing => LightHelicopter::new(150.0, SPEED),
            Lane::Post => LightHelicopter::new(POST.1.0, 0.0),
            Lane::Deck => LightHelicopter::over_deck(DECK.0),
            Lane::Dusty => LightHelicopter::new(DUSTY[1], 0.0),
        };
        let field = matches!(lane, Lane::Dusty).then(DryField::new);
        let mut out = Self { lane, craft, acted: false, swept: [None; 2], field };
        match (lane, &mut out.craft) {
            (Lane::Descent, Some(craft)) => craft.pilot.sink(SINK.0),
            (Lane::Post, Some(craft)) => {
                let _ = craft.post(POST.0);
            }
            (Lane::Icing, Some(craft)) => craft.enter_cloud(),
            (Lane::Dusty, Some(craft)) => craft.pilot.hold(DUSTY[0], 0.0),
            _ => {}
        }
        out
    }

    /// The world, to draw; `None` only if it could not be built.
    #[must_use]
    pub fn world(&self) -> Option<&World> {
        self.craft.as_ref().map(|c| &c.world)
    }

    /// The lane's one act: between the hovers, out of the ring (and back into it), the engine stopped, the nose
    /// pushed over, on into the post.
    pub fn act(&mut self) {
        let Some(craft) = &mut self.craft else { return };
        self.acted = !self.acted;
        match self.lane {
            Lane::Hover => craft.pilot.hold(if self.acted { HOVERS[1] } else { HOVERS[0] }, 0.0),
            Lane::Dusty => craft.pilot.hold(if self.acted { DUSTY[1] } else { DUSTY[0] }, 0.0),
            Lane::Descent if self.acted => {
                let height = craft.reading().map_or(0.0, |r| r.height);
                craft.pilot.hold(height, SINK.1);
            }
            Lane::Descent => craft.pilot.sink(SINK.0),
            Lane::EngineOut => craft.pilot.cut(),
            Lane::PushOver => craft.pilot.push_over(),
            Lane::Post => craft.pilot.hold(POST.1.0, POST.1.1),
            Lane::Deck if self.acted => craft.pilot.settle(DECK.1),
            Lane::Deck => craft.pilot.hold(DECK.0, 0.0),
            Lane::Icing => {
                if let Some(cloud) = &mut craft.cloud {
                    cloud.heated = self.acted;
                }
            }
        }
    }

    /// One 60 fps frame: four steps.
    pub fn frame(&mut self) {
        let Some(craft) = &mut self.craft else { return };
        for _ in 0..PER_FRAME {
            self.swept = [&craft.main, &craft.tail].map(|m| tips(&craft.world, m).map(|(_, out)| out));
            let _ = craft.step();
        }
        if let Some(field) = &mut self.field {
            field.frame(craft);
        }
    }

    /// What the readouts show.
    #[must_use]
    pub fn instruments(&self) -> Option<Instruments> {
        let craft = self.craft.as_ref()?;
        let state = &craft.main.state;
        let set = craft.run.controls();
        Some(Instruments {
            reading: craft.reading()?,
            thrust: craft.main.last().force.z,
            inflow: state.inflow.states[0] * state.scale(),
            flap: state.flap(&craft.main.rotor, 0),
            swashplate: [set.collective.value(), set.sine.value(), set.cosine.value()],
            hands: craft.run.hands().map(kn_units::Newtons::value),
            phase: craft.pilot.phase(),
            damage: (craft.struck().len(), craft.beheaded()),
            ice: craft.cloud.as_ref().map(|cloud| {
                let pull = craft.main.last().force;
                (state.ice(&craft.main.rotor).value(), cloud.thrown, det::hypot(pull.x, pull.y), cloud.heated)
            }),
        })
    }

    /// The dust in the air over the dry field.
    #[must_use]
    pub fn dust(&self) -> Option<&Cloud> {
        self.field.as_ref().map(DryField::cloud)
    }

    /// How much of the light from the ground `off` metres ahead reaches the pilot's eyes, and the dust they breathe, g/m³, over
    /// the dry field.
    #[must_use]
    pub fn browned(&self, off: f64) -> Option<[f64; 2]> {
        self.field.as_ref()?.browned(self.place()?, off)
    }

    /// Where the helicopter is, for the camera to follow.
    #[must_use]
    pub fn place(&self) -> Option<DVec3> {
        let craft = self.craft.as_ref()?;
        Some(craft.world.pose(craft.main.carrier)?.position)
    }

    /// The sea's height at `(x, z)`, m, where there is one under it.
    #[must_use]
    pub fn sea(&self, x: f64, z: f64) -> Option<f64> {
        Some(self.craft.as_ref()?.deck.as_ref()?.sea(DVec3::new(x, 0.0, z)))
    }

    /// The ice on the blades' leading edges, as boxes (size, m, and place), ten times as thick as it is.
    #[must_use]
    pub fn ice(&self) -> Vec<(DVec3, Pose)> {
        let Some(craft) = &self.craft else { return Vec::new() };
        let mounts = [&craft.main, &craft.tail].into_iter().filter(|m| !craft.world.is_broken(m.shaft));
        mounts
            .flat_map(|mount| {
                let edge = 0.5 * mount.rotor.blade.chord.value();
                mount.state.iced(&mount.rotor).filter_map(move |(b, r, width, thick)| {
                    let thick = 10.0 * thick.value();
                    // The rotor turns toward +e_T, which is the blade's +y.
                    let place = along(&craft.world, mount, b, DVec3::new(r.value(), edge + 0.5 * thick, 0.0))?;
                    Some((DVec3::new(width.value(), thick, 0.03), place))
                })
            })
            .collect()
    }

    /// The main and tail rotors' blades and discs, those still on.
    #[must_use]
    pub fn sweeps(&self) -> Vec<Sweep> {
        let Some(craft) = &self.craft else { return Vec::new() };
        let mounts = [&craft.main, &craft.tail].into_iter().zip(self.swept);
        mounts
            .filter(|(mount, _)| !craft.world.is_broken(mount.shaft))
            .filter_map(|(mount, before)| {
                let blade = &mount.rotor.blade;
                let (radius, chord) = (blade.radius.value(), blade.chord.value());
                let blades = (0..blade.count).filter_map(|b| whole(&craft.world, mount, b)).collect();
                let (middle, out) = tips(&craft.world, mount)?;
                let across = before.unwrap_or(out).cross(out);
                let hub = craft.world.pose(mount.carrier)?.compose(&mount.hub).rotation * DVec3::Z;
                let normal = across.try_normalize().map_or(hub, |n| n * n.dot(hub).signum());
                let turned = before.map_or(0.0, |b| across.length().atan2(b.dot(out)));
                Some(Sweep {
                    blades,
                    rate: turned * f64::from(STEPS) * across.dot(normal).signum(),
                    disc: Pose::new(middle, DQuat::from_rotation_arc(DVec3::X, normal)),
                    radius: out.length(),
                    covers: f64::from(blade.count) * chord / (core::f64::consts::TAU * 0.7 * radius),
                })
            })
            .collect()
    }

    /// What the world's bodies and the rotors do not show, as boxes (size, m, and place): the airframe round the fuselage's box, and
    /// the swashplate under the main
    /// rotor, raised by the collective and tilted by the cyclic.
    #[must_use]
    pub fn parts(&self) -> Vec<(DVec3, Pose)> {
        let Some(craft) = &self.craft else { return Vec::new() };
        let mut out = Vec::new();
        if let Some(carrier) = craft.world.pose(craft.main.carrier) {
            let set = craft.run.controls();
            // A blade's pitch is the ring's height at its azimuth over a 0.1 m arm: up at ψ = 90° for the sine.
            let normal = DVec3::new(-set.cosine.value(), -set.sine.value(), 1.0).normalize();
            let tilt = DQuat::from_rotation_arc(DVec3::Z, normal);
            let up = 0.1 * det::sin(set.collective.value()) - 0.3;
            let hub = carrier.compose(&craft.main.hub);
            out.extend(airframe().into_iter().map(|(size, at)| (size, carrier.compose(&at))));
            out.push((DVec3::new(0.35, 0.35, 0.03), hub.compose(&Pose::new(DVec3::Z * up, tilt))));
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::{Helipad, Lane};

    /// Let down onto the dry field, the helicopter raises dust round itself: ten seconds on its pilot sees less of the ground 30 m
    /// ahead and breathes some. Its loose silt lies at the height its skids come to. Climbing back up it leaves the dust under it.
    #[test]
    fn it_settles_into_its_own_dust() {
        let mut pad = Helipad::new(Lane::Dusty);
        let browned = |pad: &Helipad| pad.browned(30.0).unwrap_or_default();
        assert!(browned(&pad)[0] > 0.999, "clear air before it comes down");
        (0..900).for_each(|_| pad.frame());
        let low = browned(&pad);
        let height = pad.instruments().map_or(0.0, |i| i.reading.height);
        println!("at {height:.2} m sees {:.2} breathes {:.3} g/m³", low[0], low[1]);
        assert!(low[0] < 0.8 && low[1] > 0.001, "{low:?} at {height}");
    }

    /// In the hover the two-bladed rotor turns 0.9 of a radian a picture; its disc lies in the plane its tips go round in, so it
    /// does not wobble with where the blades happen to be, is as wide as they reach and stands on the mast's top.
    #[test]
    fn a_rotors_disc_lies_where_its_tips_go_round() {
        let mut pad = Helipad::new(Lane::Hover);
        assert!(pad.sweeps().iter().all(|s| s.rate.abs() < 1e-9), "nothing has turned yet");
        let mut last = None;
        for n in 0..120 {
            pad.frame();
            let sweeps = pad.sweeps();
            assert_eq!(sweeps.iter().map(|s| s.blades.len()).collect::<Vec<_>>(), [2, 2]);
            let main = &sweeps[0];
            let normal = main.disc.rotation * kn_math::DVec3::X;
            assert!((35.0..70.0).contains(&main.rate) && normal.y > 0.95, "{main:?}");
            for (size, pose) in &main.blades {
                let tip = pose.transform_point(kn_math::DVec3::X * (0.5 * size.x)) - main.disc.position;
                assert!(tip.dot(normal).abs() < 0.01 * main.radius && (tip.length() / main.radius - 1.0).abs() < 0.01);
            }
            if let Some(last) = last.replace(normal)
                && n > 30
            {
                assert!(normal.angle_between(last) < 0.02, "{n}: {normal} {last}");
            }
        }
    }
}
