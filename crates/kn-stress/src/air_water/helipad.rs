//! The helicopter bench (`air-water.md` §8.2, bench 2): [`super::light`]'s helicopter down its lanes, a hover near
//! the ground and one clear of it, a straight descent into its own wake and the way out, an engine failure, a push-over
//! that bumps its mast off, a post its blades break on, and a cruise in an icing cloud.
//!
//! A hand does one thing on each lane ([`Helipad::act`]): on the hovers it moves the helicopter between near the ground
//! and clear of it, on the descent it flies ahead out of the ring, on the next it stops the engine, then it pushes over,
//! flies on into the post, and in the cloud it switches the blades' heaters.

use kn_couple_air_water::RotorMount;
use kn_math::{DQuat, DVec3, det};
use kn_physics::{Pose, World};

use super::fleet::PER_FRAME;
use super::light::{LightHelicopter, Phase, Reading, SPEED};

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
            Self::Icing => Self::Hover,
        }
    }
}

/// The heights the hover lane holds, m: the skids 1 m up, the hub 0.94 radii above the ground, and clear of it.
const HOVERS: [f64; 2] = [1.0, 30.0];
/// The rate the descent sinks at and the speed ahead it flies out at, m/s.
const SINK: (f64, f64) = (7.0, 12.0);

/// The post's place on the last lane, m ahead and to starboard, and the height, m, and speed, m/s, it is flown into at.
const POST: ((f64, f64), (f64, f64)) = ((8.0, 1.0), (6.0, 3.0));

/// The helicopter on its lane.
pub struct Helipad {
    /// The lane.
    pub lane: Lane,
    craft: Option<LightHelicopter>,
    /// Whether the lane's one act has been done.
    acted: bool,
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
        };
        let mut out = Self { lane, craft, acted: false };
        match (lane, &mut out.craft) {
            (Lane::Descent, Some(craft)) => craft.pilot.sink(SINK.0),
            (Lane::Post, Some(craft)) => {
                let _ = craft.post(POST.0);
            }
            (Lane::Icing, Some(craft)) => craft.enter_cloud(),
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
            Lane::Descent if self.acted => {
                let height = craft.reading().map_or(0.0, |r| r.height);
                craft.pilot.hold(height, SINK.1);
            }
            Lane::Descent => craft.pilot.sink(SINK.0),
            Lane::EngineOut => craft.pilot.cut(),
            Lane::PushOver => craft.pilot.push_over(),
            Lane::Post => craft.pilot.hold(POST.1.0, POST.1.1),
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
            let _ = craft.step();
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

    /// Where the helicopter is, for the camera to follow.
    #[must_use]
    pub fn place(&self) -> Option<DVec3> {
        let craft = self.craft.as_ref()?;
        Some(craft.world.pose(craft.main.carrier)?.position)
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
                    let place = along(craft, mount, b, DVec3::new(r.value(), edge + 0.5 * thick, 0.0))?;
                    Some((DVec3::new(width.value(), thick, 0.03), place))
                })
            })
            .collect()
    }

    /// What the world's bodies do not show, as boxes (size, m, and place): the main and tail rotors' blades at their
    /// flap, as long as they are left, and the swashplate under the main rotor, raised by the collective and tilted by
    /// the cyclic.
    #[must_use]
    pub fn parts(&self) -> Vec<(DVec3, Pose)> {
        let Some(craft) = &self.craft else { return Vec::new() };
        let mut out = Vec::new();
        for mount in [&craft.main, &craft.tail] {
            let blade = &mount.rotor.blade;
            let (radius, chord) = (blade.radius.value(), blade.chord.value());
            if craft.world.is_broken(mount.shaft) {
                continue;
            }
            for b in 0..blade.count {
                let radius = radius * mount.state.left(b);
                if let Some(blade) = along(craft, mount, b, DVec3::X * (radius / 2.0)) {
                    out.push((DVec3::new(radius, chord, 0.02), blade));
                }
            }
        }
        if let Some(carrier) = craft.world.pose(craft.main.carrier) {
            let set = craft.run.controls();
            // A blade's pitch is the ring's height at its azimuth over a 0.1 m arm: up at ψ = 90° for the sine.
            let normal = DVec3::new(-set.cosine.value(), -set.sine.value(), 1.0).normalize();
            let tilt = DQuat::from_rotation_arc(DVec3::Z, normal);
            let up = 0.1 * det::sin(set.collective.value()) - 0.3;
            let hub = carrier.compose(&craft.main.hub);
            out.push((DVec3::new(0.35, 0.35, 0.03), hub.compose(&Pose::new(DVec3::Z * up, tilt))));
        }
        out
    }
}

/// The place `at` on blade `b` of `mount`, in the blade's own axes: `x` out along it, `y` toward its leading edge and `z`
/// up its normal, at its azimuth and flap now.
fn along(craft: &LightHelicopter, mount: &RotorMount, b: u32, at: DVec3) -> Option<Pose> {
    let hub = craft.world.pose(mount.carrier)?.compose(&mount.hub);
    let share = f64::from(b) / f64::from(mount.rotor.blade.count.max(1));
    let psi = mount.state.azimuth.value() + core::f64::consts::TAU * share;
    // Out along the blade, up by its flap about the axis −e_T.
    let turn = DQuat::from_rotation_z(psi) * DQuat::from_rotation_y(-mount.state.flap(&mount.rotor, b));
    Some(hub.compose(&Pose::new(turn * at, turn)))
}
