//! Bench 2's helicopter on the ground: one of AW3's ([`super::heli`]) run up on its undercarriage, with its blades' lag dampers as they
//! should be and with them worn out (`docs/catalogue/aero.md`, `rotor_hub`; `air-water-aero.md` §4.4).
//!
//! Nothing here knows ground resonance. The fuselage rocks on four oleo legs, the blades swing on their drag hinges
//! (`kn_aero_rotor::lag`), and as the rotor speeds up the rate their middle goes round at passes the rate the fuselage rocks at. With their
//! dampers the two do no more than shiver there. Without, each feeds the other on the rotor's turning, until the blades beat on their stops,
//! nearly half a metre of their middle off the shaft drags the mast round, and the whole machine hops on its legs.

use kn_couple_air_water::{Medium, Wash};
use kn_math::{DVec3, det};
use kn_physics::{BodyDesc, BodyId, JointMotion, Material, Pose, Settings, Shape, World};
use kn_units::{Joules, KilogramsPerCubicMeter, MetersPerSecond, NewtonMeterSecondsPerRadian, PascalSeconds};

use super::boat::GRAVITY;
use super::heli::{DRAGS, Helicopter, MAIN, Role, airframe};
use super::seen::{Seen, rotor};

/// Its feet, the fuselage's axes, m.
const FEET: [DVec3; 4] = [
    DVec3::new(1.5, -1.6, -1.2),
    DVec3::new(1.5, -1.6, 1.2),
    DVec3::new(-1.5, -1.6, -1.2),
    DVec3::new(-1.5, -1.6, 1.2),
];
/// Each leg's spring and damping, up and down and sideways: N/m and N·s/m; and what the ground holds.
const UP: (f64, f64) = (3.0e5, 2_000.0);
const ASIDE: (f64, f64) = (4.0e5, 1_000.0);
const GRIP: f64 = 0.7;
/// The run-up: the share of its speed the rotor turns at first, and how long it takes to all of it, s.
const RUN: (f64, f64) = (0.3, 25.0);
/// What is left of a worn-out lag damper.
const WORN: f64 = 0.02;
/// The work that breaks a main blade, J.
const THROUGH: f64 = 6_000.0;

/// How it runs.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Shaking {
    /// Its rotor's speed over its full speed.
    pub rotor: f64,
    /// How far the blades' middle stands off the shaft, m.
    pub off: f64,
    /// The most any blade is swung on its drag hinge, rad.
    pub lag: f64,
    /// The most its mast has swayed to either side in the last second, m.
    pub sways: f64,
    /// Its fuselage's lean from upright, rad.
    pub leans: f64,
    /// How many blows its blades have struck.
    pub struck: u32,
}

/// The bench.
pub struct RunUp {
    /// Whether its lag dampers are worn out.
    pub worn: bool,
    world: World,
    craft: Option<Helicopter>,
    /// Where each foot stands on the ground, if it does.
    stuck: [Option<DVec3>; 4],
    wash: Wash,
    now: f64,
    struck: u32,
    /// The least and most its mast's head has been to its side this second, and how far apart they were in the last, m.
    span: ([f64; 2], f64),
}

impl Default for RunUp {
    fn default() -> Self {
        Self::new(false)
    }
}

impl RunUp {
    /// It on its legs with its rotor turning slowly, its lag dampers `worn` or not.
    #[must_use]
    pub fn new(worn: bool) -> Self {
        let mut world = World::new(Settings { gravity: DVec3::Y * -GRAVITY, ..Settings::default() });
        let apron = Shape::cuboid(DVec3::new(60.0, 1.0, 60.0));
        let _ = world.add_body(&BodyDesc::fixed(apron, Material::CONCRETE, Pose::at(DVec3::Y * -0.5)));
        let at = DVec3::Y * (-FEET[0].y - 0.03);
        let mut craft = Helicopter::turning(&mut world, Role::Parked, at, 1, RUN.0);
        if let Some(craft) = &mut craft
            && let (true, Some(lag)) = (worn, &mut craft.main.lag)
        {
            lag.hinge.damper = NewtonMeterSecondsPerRadian::new(WORN * DRAGS.damper.value());
        }
        let span = ([0.0; 2], 0.0);
        Self { worn, world, craft, stuck: [None; 4], wash: Wash::default(), now: 0.0, struck: 0, span }
    }

    /// The bench's one act: the other dampers, from the start.
    pub fn act(&mut self) {
        *self = Self::new(!self.worn);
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
        self.stand(dt);
        let medium = Medium {
            wind: DVec3::ZERO,
            density: KilogramsPerCubicMeter::new(1.225),
            viscosity: PascalSeconds::new(1.789_4e-5),
            sound: MetersPerSecond::new(340.3),
        };
        if let Some(craft) = &mut self.craft {
            let (from, long) = RUN;
            craft.governed = MAIN.3 * det::min(from + (1.0 - from) * self.now / long, 1.0);
            // A blade broken, its pilot shuts it down.
            if self.struck > 0 {
                craft.cut();
            }
            craft.fly(&mut self.world, &medium, DVec3::ZERO, (0.0, (&self.wash, 0)));
            for blow in craft.main.strike(&mut self.world, Joules::new(THROUGH), Some(&|_| 0.0), &[]) {
                if let Some(piece) = blow.thrown {
                    self.struck = self.struck.saturating_add(1);
                    let _ = self.world.add_body(&piece.body(Material::ALUMINIUM));
                }
            }
            self.wash.read(&self.world, [&craft.main, &craft.tail].map(|r| (r, medium)));
        }
        self.world.step();
        self.now += dt;
        let head = self.pose().map_or(0.0, |p| p.transform_point(MAIN.4).z);
        let ([low, high], _) = self.span;
        self.span.0 = [det::min(low, head), det::max(high, head)];
        if self.now.floor() > (self.now - dt).floor() {
            self.span = ([head; 2], self.span.0[1] - self.span.0[0]);
        }
    }

    /// Its feet's hold of the ground over the coming step.
    fn stand(&mut self, dt: f64) {
        let Some(id) = self.fuselage() else { return };
        let (Some(pose), Some((v, w))) = (self.world.pose(id), self.world.velocity(id)) else { return };
        for (foot, stuck) in FEET.into_iter().zip(&mut self.stuck) {
            let at = pose.transform_point(foot);
            let moves = v + w.cross(at - pose.position);
            let up = det::max(-UP.0 * at.y - UP.1 * moves.y, 0.0);
            if at.y >= 0.0 || up <= 0.0 {
                *stuck = None;
                continue;
            }
            let level = |a: DVec3| DVec3::new(a.x, 0.0, a.z);
            let from = stuck.get_or_insert(level(at));
            let pull = level(*from - at) * ASIDE.0 - level(moves) * ASIDE.1;
            let (most, size) = (GRIP * up, pull.length());
            let hold = if size > most {
                // It slides, taking its place along.
                *from += level(moves) * dt;
                pull * (most / size)
            } else {
                pull
            };
            self.world.apply_force(id, hold + DVec3::Y * up, at);
        }
    }

    /// The world.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// Its fuselage.
    fn fuselage(&self) -> Option<BodyId> {
        self.craft.as_ref().map(Helicopter::fuselage)
    }

    /// Where its fuselage is.
    fn pose(&self) -> Option<Pose> {
        self.world.pose(self.fuselage()?)
    }

    /// Its rotors turning and its legs, to draw.
    #[must_use]
    pub fn seen(&self) -> Seen {
        let mut out = Seen::default();
        if let (Some(craft), Some(pose)) = (&self.craft, self.pose()) {
            out.sweeps.extend([&craft.main, &craft.tail].into_iter().filter_map(|r| rotor(&self.world, r)));
            out.plates.extend(airframe(&pose));
            out.plates.extend(FEET.map(|foot| {
                let long = -foot.y - 1.0;
                (DVec3::new(0.12, long, 0.12), pose.compose(&Pose::at(foot + DVec3::Y * (0.5 * long))))
            }));
        }
        out
    }

    /// How it runs.
    #[must_use]
    pub fn shaking(&self) -> Option<Shaking> {
        let (craft, pose) = (self.craft.as_ref()?, self.pose()?);
        let turning = match self.world.joint_motion(craft.main.shaft) {
            Some(JointMotion::Turning { rate, .. }) => rate.value(),
            _ => 0.0,
        };
        let blades = craft.main.rotor.blade.count;
        Some(Shaking {
            rotor: turning / MAIN.3,
            off: craft.main.lag.as_ref().map_or(0.0, |lag| lag.off(&craft.main.rotor)),
            lag: (0..blades).map(|b| craft.main.ahead(b).abs()).fold(0.0, f64::max),
            sways: 0.5 * self.span.1,
            leans: det::acos(det::clamp((pose.rotation * DVec3::Y).y, -1.0, 1.0)),
            struck: self.struck,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Sound, its blades' middle never comes 10 mm off the shaft from 30 % of its speed to all of it, and its mast stands to within 5 mm; worn
    /// out, their middle is more than 0.2 m off it by the time it is at half speed, and its mast sways more than 40 mm.
    #[test]
    fn it_shakes_itself_apart_only_with_its_lag_dampers_worn_out() {
        for worn in [false, true] {
            let mut run = RunUp::new(worn);
            let (mut off, mut sways) = (0.0_f64, 0.0_f64);
            for k in 0..30 * 60 {
                run.frame();
                if k % 60 == 59 {
                    let s = run.shaking().unwrap();
                    (off, sways) = (off.max(s.off), sways.max(s.sways));
                }
            }
            let last = run.shaking().unwrap();
            println!("worn {worn}: {off} m off, sways {sways} m, {last:?}");
            assert!(last.rotor > 0.9, "{last:?}");
            assert!(if worn { off > 0.2 && sways > 0.04 } else { off < 0.01 && sways < 0.005 }, "{off} and {sways} m");
        }
    }
}
