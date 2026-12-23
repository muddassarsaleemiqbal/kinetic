//! Bench 7's corner: a pickup's front wheel on its own links, every one a body, its frame bolted down and its foot moved and pushed as a kinematics and
//! compliance rig does (`PLAN.md` §17.6a: "wheels and links are real bodies, giving bump steer, toe change, anti-dive"; Gillespie, *Fundamentals of
//! Vehicle Dynamics*, SAE 1992, chapters 7 and 8; Milliken and Milliken, *Race Car Vehicle Dynamics*, SAE 1995, chapter 17).
//!
//! Two arms, a knuckle on a ball at each arm's end, a tie rod to a rack, a coil-over to the lower arm, and the wheel locked to the knuckle. Nothing says how it
//! leans or steers itself: that is where the links lie. Raise the rod's end on the rack, and the wheel steers at every bump; tilt the upper
//! arm's axis, and braking no longer dips the nose as far. The arms hang on hard pivots or in rubber bushes, two to an arm, and one of those can be
//! torn ([`Bushes`]): then a push at the foot steers the wheel too. The ball under the knuckle wears in its socket ([`WornStud`]), and one that has run
//! dry behind a torn boot knocks, then lets its stud go, and the wheel folds.

use kn_couple_damage::WornStud;
use kn_math::DVec3;
use kn_physics::{
    BodyDesc, BodyId, Compliance, Drive, JointFriction, JointId, JointKind, Material, Mount, Mounting, Settings, World,
};
use kn_units::{
    CubicMeters, Kelvin, Meters, NewtonMeters, NewtonSecondsPerMeter, Newtons, NewtonsPerMeter, Radians, Seconds,
};
use kn_wear::{BallStud, RubberMount};

use crate::rig::{Rig, along, cuboid, cylinder};

mod links;
#[cfg(test)]
mod tests;

pub use links::{Links, Stand};

/// The hubs' height over the ground, and the wheel's middle out from the vehicle's, m: a pickup's on 265/70R16.
const HIGH: f64 = 0.39;
const OUT: f64 = 0.8;
/// Half of what an arm's two bushes stand apart, m.
const APART: f64 = 0.16;
/// The strut's spring, N/m, how far it is pressed here, m, its stroke either way, m, and its damper, N·s/m.
const SPRING: [f64; 4] = [82e3, 0.078, 0.08, 6e3];
/// The rack's slide: its stroke either way, m, and how stiffly it is held, N/m and N·s/m.
const RACK: [f64; 3] = [0.06, 2e7, 1e5];
/// A bush, new: its stiffness across its bolt, N/m, along it as a share of that, and its rubber's loss (estimates of a pickup's front arm's).
const BUSH: [f64; 3] = [12e6, 0.1, 0.15];
/// Its sleeve in its eye, torn: its play, m, and its stiffness once it has gone through that, N/m.
const EYE: [f64; 2] = [3e-3, 40e6];
/// Its rubber, m³ and m thick, how warm it is, °C, and what a year works it, h.
const RUBBER: [f64; 4] = [4e-5, 0.01, 40.0, 700.0];
/// What stands on the lower ball on the road, N, how far it turns in a kilometre, rad (both estimates), and how far it has gone with its boot torn, km.
const ROAD: [f64; 3] = [6e3, 20.0, 36_000.0];
/// What a ball joint's preload takes to turn, N·m (a car's sound one; of its class): what stills the wheel once it hangs. The rig's own pushes are hundreds of times that.
const TURNS: f64 = 12.0;
/// How far the foot is moved either way, m; pushed to the side, and back as a brake pushes it, N.
const TRAVEL: f64 = 0.06;
const SIDE: f64 = 4e3;
const BACK: f64 = 5e3;
/// How long it settles first, and a test takes, s.
const SETTLES: f64 = 1.0;
const TAKES: f64 = 8.0;
/// What the rig holds the wheel's height with, N/m.
const HOLDS: f64 = 4e5;

/// What the rig does to the wheel.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Push {
    /// Up and down.
    #[default]
    Bounce,
    /// Steered from lock to lock at its height.
    Steer,
    /// Pushed in and out at the foot, its load as it stands.
    Side,
    /// Pushed back at the foot as a locked brake does, its load as it stands.
    Brake,
}

impl Push {
    /// The next.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Bounce => Self::Steer,
            Self::Steer => Self::Side,
            Self::Side => Self::Brake,
            Self::Brake => Self::Bounce,
        }
    }
}

/// What the arms turn in.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Bushes {
    /// Hard bearings, as a racing car's.
    #[default]
    Hard,
    /// Rubber, new.
    Rubber,
    /// Rubber of fifteen years, the lower arm's rear bush torn through.
    Torn,
}

impl Bushes {
    /// The next.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Hard => Self::Rubber,
            Self::Rubber => Self::Torn,
            Self::Torn => Self::Hard,
        }
    }

    /// One of them, `rear` of the lower arm or not.
    fn mount(self, at: DVec3, axis: DVec3, rear: bool) -> Mount {
        let [new, soft, loss] = BUSH;
        let [volume, thick, warm, hours] = RUBBER;
        let mut rubber = RubberMount::new(NewtonsPerMeter::new(new), CubicMeters::new(volume), Meters::new(thick));
        if self == Self::Torn {
            let hours = Seconds::new(15.0 * hours * 3600.0);
            rubber.heat(hours, Kelvin::from_celsius(warm).unwrap_or(Kelvin::STANDARD_AMBIENT));
        }
        let torn = self == Self::Torn && rear;
        if torn {
            rubber.tear();
        }
        let k = rubber.stiffness();
        // Its own y and z lie across the bolt.
        let stiffness = [k * soft, k, k];
        let omega = core::f64::consts::TAU * 10.0;
        let damping = |k: NewtonsPerMeter| NewtonSecondsPerMeter::new((k.value() * loss / omega).max(2e3));
        let mount = Mount { at, axes: along(axis), stiffness, damping: stiffness.map(damping), ..Mount::default() };
        let [play, steel] = EYE;
        if torn { mount.with_snubber(Meters::new(play), NewtonsPerMeter::new(steel)) } else { mount }
    }
}

/// How the corner is built.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Setting {
    /// What is done to it.
    pub push: Push,
    /// What its arms turn in.
    pub bushes: Bushes,
    /// Whether its lower ball's boot tore 36 000 km ago.
    pub dry: bool,
    /// How far the rod's end on the rack is raised over its best place, m.
    pub raised: f64,
    /// How far the upper arm's axis is tilted, its front end up, rad.
    pub tilt: f64,
}

impl Setting {
    /// Its hard points.
    #[must_use]
    pub fn links(&self) -> Links {
        let p = |x: f64, y: f64, z: f64| DVec3::new(x, HIGH + y, z);
        let axis = DVec3::new(kn_math::det::cos(self.tilt), kn_math::det::sin(self.tilt), 0.0);
        Links {
            lower: [p(0.0, -0.09, 0.34), DVec3::X, p(0.0, -0.12, 0.72)],
            upper: [p(0.0, 0.16, 0.42), axis, p(-0.02, 0.18, 0.68)],
            // Aimed at the arms' instant centre and ended on the line of their pivots, travel does not steer the wheel (Gillespie, chapter 8).
            rod: [p(-0.14, -0.0547 + self.raised, 0.3513), p(-0.14, -0.075, 0.714)],
            wheel: p(0.0, 0.0, OUT),
            radius: HIGH,
        }
    }
}

/// What the rig reads.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Reading {
    /// Time since it was built, s.
    pub time: f64,
    /// How the wheel stands.
    pub stand: Stand,
    /// How far the rack is out, m.
    pub rack: f64,
    /// What the ground pushes its foot with: back, up and out, N.
    pub push: [f64; 3],
    /// The upward push it stands under at its own height, N.
    pub load: f64,
    /// Its lower ball's play, m, what holds it in its socket, N, and whether it is out.
    pub ball: (f64, f64, bool),
}

/// The corner on its rig.
pub struct Corner {
    setting: Setting,
    links: Links,
    world: World,
    wheel: BodyId,
    rack: JointId,
    /// Its frame, its two arms, its knuckle, its rack and its rod.
    parts: [BodyId; 6],
    ball: WornStud,
    /// Its other balls.
    balls: [JointId; 3],
    reading: Reading,
}

impl Corner {
    /// The corner as `setting` says, at its own height. `None` if a part cannot be built.
    #[must_use]
    pub fn new(setting: Setting) -> Option<Self> {
        let links = setting.links();
        let mut world = World::new(Settings::default());
        // The frame's rail, between the arms' pivots and the vehicle's middle.
        let rail = BodyDesc::fixed(
            cuboid(0.44, 0.3, 0.12),
            Material::STEEL,
            kn_physics::Pose::at(DVec3::new(0.0, HIGH + 0.05, 0.2)),
        );
        let frame = world.add_body(&rail).ok()?;
        world.set_group(frame, 1);
        let mut rig = Rig::new(&mut world, 1);
        let bar = |rig: &mut Rig<'_>, a: DVec3, b: DVec3, wide: f64| {
            rig.part(cuboid((b - a).length(), 0.03, wide), Material::STEEL, (a + b) * 0.5, along(b - a))
        };
        let arm = |rig: &mut Rig<'_>, [pivot, axis, ball]: [DVec3; 3], lower: bool| {
            let arm = bar(rig, pivot, ball, if lower { 0.12 } else { 0.08 })?;
            if setting.bushes == Bushes::Hard {
                rig.joint(JointKind::Hinge { limits: None }, frame, arm, pivot, axis)?;
                return Some(arm);
            }
            let place = rig.world.pose(frame)?.inverse();
            let mounts = [APART, -APART]
                .map(|x| setting.bushes.mount(place.transform_point(pivot + axis * x), axis, lower && x < 0.0));
            rig.world.add_mounting(frame, arm, &Mounting::new(&mounts)?).ok()?;
            Some(arm)
        };
        let lower = arm(&mut rig, links.lower, true)?;
        let upper = arm(&mut rig, links.upper, false)?;
        let ([.., low], [.., high]) = (links.lower, links.upper);
        let knuckle = bar(&mut rig, low, high, 0.08)?;
        let ball = rig.joint(JointKind::Ball, lower, knuckle, low, DVec3::X)?;
        let above = rig.joint(JointKind::Ball, knuckle, upper, high, DVec3::X)?;
        let [inner, outer] = links.rod;
        let [stroke, held, damped] = RACK;
        let at = DVec3::new(inner.x, inner.y, inner.z - 0.2);
        let slid = rig.part(cylinder(0.015, 0.4), Material::STEEL, at, along(DVec3::Z))?;
        let limits = Some([-stroke, stroke].map(Meters::new));
        let mut desc = rig.desc(JointKind::Slider { limits }, frame, slid, at, DVec3::Z)?;
        desc.compliance = Compliance {
            linear_stiffness: NewtonsPerMeter::new(held),
            linear_damping: NewtonSecondsPerMeter::new(damped),
            ..Compliance::default()
        };
        let rack = rig.add(frame, slid, &desc)?;
        let rod = bar(&mut rig, inner, outer, 0.03)?;
        let balls = [
            above,
            rig.joint(JointKind::Ball, slid, rod, inner, DVec3::X)?,
            rig.joint(JointKind::Ball, rod, knuckle, outer, DVec3::X)?,
        ];
        strut(&mut rig, (frame, lower), [DVec3::new(0.0, HIGH + 0.42, 0.46), DVec3::new(0.0, HIGH - 0.09, 0.60)])?;
        let wheel = rig.part(cylinder(0.6 * HIGH, 0.2), Material::ALUMINIUM, links.wheel, along(DVec3::Z))?;
        rig.joint(JointKind::Fixed, knuckle, wheel, links.wheel, DVec3::X)?;
        // The arm's socket holds the knuckle down on the spring, so the way out is up.
        let mut stud = BallStud::car();
        if setting.dry {
            let [load, turns, far] = ROAD;
            stud.bush.grease = 0.0;
            stud.bush.turn(Newtons::new(load), Radians::new(turns * far));
        }
        let ball = WornStud::new(ball, stud, DVec3::NEG_Y);
        Some(Self {
            setting,
            links,
            world,
            wheel,
            rack,
            parts: [frame, lower, upper, knuckle, slid, rod],
            ball,
            balls,
            reading: Reading::default(),
        })
    }

    /// How it was built.
    #[must_use]
    pub const fn setting(&self) -> Setting {
        self.setting
    }

    /// Its hard points.
    #[must_use]
    pub const fn links(&self) -> &Links {
        &self.links
    }

    /// Half its vehicle's track, m.
    #[must_use]
    pub const fn half_track(&self) -> f64 {
        OUT
    }

    /// Its world.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// Its wheel, its radius and its width, to draw it.
    #[must_use]
    pub const fn wheel(&self) -> (BodyId, [f64; 2]) {
        (self.wheel, [HIGH, 0.265])
    }

    /// Its frame, its lower and its upper arm, its knuckle, its rack and its rod, to tell them apart when drawn.
    #[must_use]
    pub const fn parts(&self) -> [BodyId; 6] {
        self.parts
    }

    /// Where the rig's pad bears on its tyre: nowhere once it has tripped.
    #[must_use]
    pub fn pad(&self) -> Option<DVec3> {
        let r = &self.reading;
        let [ahead, out] = r.stand.foot;
        (!r.ball.2).then(|| DVec3::new(ahead, r.stand.up, out))
    }

    /// What it reads.
    #[must_use]
    pub const fn reading(&self) -> Reading {
        self.reading
    }

    /// What the links alone would have the wheel do now.
    #[must_use]
    pub fn by_links(&self) -> Option<Stand> {
        self.links.at(self.reading.stand.up, self.reading.rack)
    }

    /// One step. True once the test is over.
    pub fn step(&mut self) -> bool {
        let dt = self.world.settings().step.value();
        let r = &mut self.reading;
        let turn = core::f64::consts::TAU * ((r.time - SETTLES) / TAKES).clamp(0.0, 1.0);
        let wave = kn_math::det::sin(turn);
        let (pose, (velocity, _)) = (
            self.world.pose(self.wheel).unwrap_or(kn_physics::Pose::IDENTITY),
            self.world.velocity(self.wheel).unwrap_or_default(),
        );
        // The rig's pad holds a height, or the load it has found the wheel to stand under at its own.
        let [mut to, mut out, mut back] = [0.0; 3];
        match self.setting.push {
            Push::Bounce => to = TRAVEL * wave,
            Push::Side => out = SIDE * wave,
            Push::Brake => back = BACK * 0.5 * (1.0 - kn_math::det::cos(turn)),
            Push::Steer => {
                let [stroke, held, _] = RACK;
                let force = Newtons::new(held * 0.8 * stroke * wave);
                self.world.set_joint_drive(self.rack, Drive::Force { force, damping: NewtonSecondsPerMeter::new(0.0) });
            }
        }
        let holds = matches!(self.setting.push, Push::Bounce | Push::Steer) || r.time < SETTLES;
        let off = to - r.stand.up;
        let up = if holds { r.load + HOLDS * off - 2e4 * velocity.y } else { r.load };
        if r.time < SETTLES {
            r.load += (up - r.load) * (dt / 0.05).min(1.0);
        }
        let foot = DVec3::new(r.stand.foot[0], pose.position.y - HIGH, r.stand.foot[1]);
        // The rig trips when the wheel lets go, and leaves it to hang.
        let [back, up, out] = if r.ball.2 { [0.0; 3] } else { [back, up, out] };
        self.world.apply_force(self.wheel, DVec3::new(-back, up, out), foot);
        self.world.step();
        let parted = self.ball.step(&mut self.world);
        if parted {
            let friction = JointFriction { torque: NewtonMeters::new(TURNS), ..JointFriction::default() };
            for joint in self.balls {
                self.world.set_joint_friction(joint, friction);
            }
        }
        r.ball = (self.ball.stud.bush.clearance_now().value(), self.ball.stud.holds().value(), r.ball.2 || parted);
        r.push = [back, up, out];
        r.time += dt;
        if let Some(pose) = self.world.pose(self.wheel) {
            // Its shape's axis is its x.
            r.stand = links::stand(pose.position, pose.rotation * DVec3::X, (self.links.wheel, HIGH));
        }
        r.rack = match self.world.joint_motion(self.rack) {
            Some(kn_physics::JointMotion::Sliding { travel, .. }) => travel.value(),
            _ => 0.0,
        };
        r.time > SETTLES + TAKES
    }
}

/// The coil-over from the frame to the lower arm.
fn strut(rig: &mut Rig<'_>, (frame, arm): (BodyId, BodyId), [top, foot]: [DVec3; 2]) -> Option<JointId> {
    let long = (foot - top).length();
    let down = (foot - top) / long;
    let [stiffness, pressed, stroke, damping] = SPRING;
    let tube = rig.part(cylinder(0.03, 0.5 * long), Material::STEEL, top + down * 0.25 * long, along(down))?;
    let rod = rig.part(cylinder(0.012, 0.55 * long), Material::STEEL, foot - down * 0.275 * long, along(down))?;
    rig.joint(JointKind::Ball, frame, tube, top, down)?;
    // Its travel is counted from where its spring is free.
    let limits = Some([-pressed - stroke, -pressed + stroke].map(Meters::new));
    let mut desc = rig.desc(JointKind::Slider { limits }, tube, rod, top + down * 0.5 * long, down)?;
    desc.anchor_parent += desc.frame_parent * DVec3::X * pressed;
    desc.compliance = Compliance {
        linear_stiffness: NewtonsPerMeter::new(stiffness),
        linear_damping: NewtonSecondsPerMeter::new(damping),
        ..Compliance::default()
    };
    let slides = rig.add(tube, rod, &desc)?;
    rig.joint(JointKind::Ball, rod, arm, foot, down)?;
    Some(slides)
}
