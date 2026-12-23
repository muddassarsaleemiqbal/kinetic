//! An aeroplane on floats (`docs/catalogue/aero.md`, `landing_gear`'s float pair): AW5's light single ([`super::aircraft`]) on two floats, off
//! the water and down onto it again.
//!
//! Each float is two hulls on struts: a forebody that planes on its own bottom ([`HullBody::planing`]) back to its step, just behind the
//! aeroplane's weight, and an afterbody that rises away behind it. At rest both carry it; with its throttle open it digs in, climbs onto its
//! step, and leaves the water when its wing has all of its weight. Nothing says when.

use kn_couple_air_water::HullBody;
use kn_hydro::HydroMesh;
use kn_math::{DQuat, DVec3, det};
use kn_physics::{
    BodyDesc, BodyId, JointDesc, JointKind, JointMotion, MassProperties, Material, Pose, Settings, Shape, World,
};
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecondSquared};

use super::aircraft::Aircraft;
use super::airframe::Parts;
use super::boat::{GRAVITY, SEA, water};
use super::pilot::{AFLOAT, Course, Pilot, Sortie};
use super::ridge::Ridge;
use super::seen::Seen;
use super::shell::vee;

/// One of a float's hulls: its size, m, its deadrise, rad, its mass, kg, and the foot of its transom on the aeroplane, m.
struct Bottom {
    size: DVec3,
    deadrise: f64,
    mass: f64,
    foot: DVec3,
}

/// Its forebody, its step 0.35 m behind the aeroplane's weight, and its afterbody, stem aft, over a step of 7 cm.
const FORE: Bottom =
    Bottom { size: DVec3::new(4.2, 0.72, 0.78), deadrise: 0.38, mass: 60.0, foot: DVec3::new(-0.35, -AFLOAT, 0.0) };
const AFT: Bottom = Bottom {
    size: DVec3::new(2.9, 0.55, 0.62),
    deadrise: 0.3,
    mass: 30.0,
    foot: DVec3::new(-0.37, 0.07 - AFLOAT, 0.0),
};
/// How far the afterbody's keel rises aft, rad, and how far each float stands to its side, m.
const RISES: f64 = 0.13;
const APART: f64 = 1.25;
/// The aeroplane's mass and its floats', kg.
const MASS: f64 = 1_175.0 + 2.0 * (FORE.mass + AFT.mass);
/// The wind it takes off and lands into, m/s, and the height it goes up to, m.
const WIND: f64 = 4.0;
const HEIGHT: f64 = 14.0;

/// How it goes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Skimming {
    /// Its speed over the water, m/s.
    pub speed: f64,
    /// How far its floats' keels are over the still water at the step, m.
    pub keel: f64,
    /// Its nose's angle over the horizon, rad.
    pub nose: f64,
    /// The share of its weight its floats carry.
    pub floats: f64,
    /// How much of that is by planing.
    pub planes: f64,
    /// Its propeller's speed, rad/s.
    pub propeller: f64,
}

/// The bench.
pub struct FloatPlane {
    world: World,
    craft: Option<Aircraft>,
    hulls: Vec<HullBody>,
    ridge: Ridge,
    now: f64,
}

impl Default for FloatPlane {
    fn default() -> Self {
        Self::new()
    }
}

impl FloatPlane {
    /// It at rest on the water, about to go.
    #[must_use]
    pub fn new() -> Self {
        let mut world = World::new(Settings { gravity: DVec3::Y * -GRAVITY, ..Settings::default() });
        // The ridge a hundred kilometres off: a level sea and a steady wind.
        let far = Ridge { origin: DVec3::X * 1.0e5, wind: DVec3::X * -WIND };
        let ridge = Ridge { origin: DVec3::new(1.0e5, -far.ground(0.0), 0.0), ..far };
        let at = DVec3::Y * (AFLOAT - 0.42);
        let course = Course { at, along: DVec3::X };
        let pilot = Pilot::new(Sortie::Floats { course, height: HEIGHT + AFLOAT, away: true });
        let pose = Pose::at(at);
        let mut hulls = Vec::new();
        let craft = Parts::add(&mut world, pose, DVec3::ZERO, 1).and_then(|parts| {
            for side in [-APART, APART] {
                hulls.push(hull(&mut world, parts.body, pose, &FORE, side, false)?);
                hulls.push(hull(&mut world, parts.body, pose, &AFT, side, true)?);
            }
            Some(Aircraft::new(&world, parts, pilot))
        });
        Self { world, craft, hulls, ridge, now: 0.0 }
    }

    /// The bench's one act: down onto the water, and off it again.
    pub fn act(&mut self) {
        if let Some(craft) = &mut self.craft
            && let Sortie::Floats { away, .. } = &mut craft.pilot.sortie
        {
            *away = !*away;
        }
    }

    /// One 60 fps frame.
    pub fn frame(&mut self) {
        for _ in 0..4 {
            let still = |_: DVec3| Meters::ZERO;
            for hull in &mut self.hulls {
                let _ = hull.load(&mut self.world, KilogramsPerCubicMeter::new(SEA), &still);
            }
            if let Some(craft) = &mut self.craft {
                craft.fly(&mut self.world, (self.now, &self.ridge), &[], false);
            }
            self.world.step();
            self.now += self.world.settings().step.value();
        }
    }

    /// The world.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// Where it is.
    #[must_use]
    pub fn place(&self) -> Option<DVec3> {
        self.world.pose(self.craft.as_ref()?.body()).map(|p| p.position)
    }

    /// Whether the body is one of its floats', whose own shells are drawn.
    #[must_use]
    pub fn is_float(&self, body: BodyId) -> bool {
        self.hulls.iter().any(|h| h.body == body)
    }

    /// Its floats' shells where they are, as triangles, to draw.
    #[must_use]
    pub fn floats(&self) -> Vec<[DVec3; 3]> {
        let shells = self.hulls.iter().filter_map(|h| Some((h, self.world.pose(h.body)?)));
        shells.flat_map(|(h, pose)| h.shell.triangles().map(move |t| t.map(|v| pose.transform_point(v)))).collect()
    }

    /// Its propeller, its wing and its tail and the struts its floats hang on, to draw.
    #[must_use]
    pub fn seen(&self) -> Seen {
        let mut out = Seen::default();
        let Some(craft) = &self.craft else { return out };
        craft.show(&self.world, &mut out);
        out.wheels.clear();
        // Its legs came off with its wheels.
        out.plates.truncate(3);
        if let Some(pose) = self.world.pose(craft.body()) {
            for (x, side) in [(1.4, -1.0), (1.4, 1.0), (-0.6, -1.0), (-0.6, 1.0)] {
                let ends = [DVec3::new(x, -0.6, 0.55 * side), DVec3::new(x, 0.7 - AFLOAT, APART * side)];
                let way = ends[1] - ends[0];
                let turn = DQuat::from_rotation_arc(DVec3::NEG_Y, way.normalize_or(DVec3::NEG_Y));
                let strut = Pose::new(0.5 * (ends[0] + ends[1]), turn);
                out.plates.push((DVec3::new(0.1, way.length(), 0.04), pose.compose(&strut)));
            }
        }
        out
    }

    /// How it goes.
    #[must_use]
    pub fn skimming(&self) -> Option<Skimming> {
        let craft = self.craft.as_ref()?;
        let (pose, (v, _)) = (self.world.pose(craft.body())?, self.world.velocity(craft.body())?);
        let carries = |h: &HullBody| h.last().force.y / (MASS * GRAVITY);
        let floats: f64 = self.hulls.iter().map(carries).sum();
        let planes: f64 = self.hulls.iter().map(|h| h.on_plane().0 * carries(h)).sum();
        Some(Skimming {
            speed: v.length(),
            keel: pose.transform_point(FORE.foot).y,
            nose: det::asin(det::clamp((pose.rotation * DVec3::X).y, -1.0, 1.0)),
            floats,
            planes: if floats > 1.0e-3 { planes / floats } else { 0.0 },
            propeller: match self.world.joint_motion(craft.propeller.shaft) {
                Some(JointMotion::Turning { rate, .. }) => rate.value(),
                _ => 0.0,
            },
        })
    }
}

/// One of a float's hulls on the aeroplane `airframe` at `pose`, `side` of its middle; stem aft and its keel rising if `astern`.
fn hull(world: &mut World, airframe: BodyId, pose: Pose, bottom: &Bottom, side: f64, astern: bool) -> Option<HullBody> {
    let Bottom { size, deadrise, mass, foot } = *bottom;
    let centre = DVec3::new(0.45 * size.x, 0.5 * size.y, 0.0);
    let turn = if astern {
        DQuat::from_rotation_z(-RISES) * DQuat::from_rotation_y(core::f64::consts::PI)
    } else {
        DQuat::IDENTITY
    };
    let at = foot + DVec3::Z * side + turn * centre;
    let shape = Shape::cuboid(DVec3::new(0.8 * size.x, 0.6 * size.y, 0.7 * size.z));
    let about = |a: f64, b: f64| mass * (a * a + b * b) / 12.0;
    let inertia = [about(size.y, size.z), about(size.x, size.z), about(size.x, size.y)];
    let place = pose.compose(&Pose::new(at, turn));
    let desc = BodyDesc::dynamic(shape, Material::ALUMINIUM, place).with_mass(MassProperties {
        mass: Kilograms::new(mass),
        inertia: inertia.map(KilogramMetersSquared::new),
        volume: shape.volume(),
    });
    let id = world.add_body(&desc).ok()?;
    world.set_group(id, 1);
    let mut joint = JointDesc::new(JointKind::Fixed, at, DVec3::ZERO, DVec3::X);
    joint.frame_child = turn.inverse();
    world.add_joint(airframe, id, &joint).ok()?;
    let shell: HydroMesh = vee(size, deadrise, 10, centre);
    // Between them the four carry it at rest, the forebodies three quarters.
    let share = if astern { 0.125 } else { 0.375 };
    let afloat = CubicMeters::new(share * MASS / SEA);
    let sea = (KilogramsPerCubicMeter::new(SEA), MetersPerSecondSquared::new(GRAVITY));
    let out = HullBody::estimated(id, shell, afloat, sea);
    let viscosity = water().viscosity;
    // The afterbody runs in the forebody's hollow, clear of what a hull of its own would drag through the water.
    Some(if astern { out } else { out.planing(viscosity) })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn it_climbs_onto_its_step_and_off_the_water_and_comes_down_again() {
        let mut plane = FloatPlane::new();
        let mut seconds = |act: bool, n: usize| {
            if act {
                plane.act();
            }
            let mut seen = Vec::new();
            for _ in 0..n * 60 {
                plane.frame();
                seen.push(plane.skimming().unwrap());
            }
            seen
        };
        let away = seconds(false, 30);
        // Its nose comes up as it climbs its own bow wave, and falls once it is up on its step, where the forebodies alone carry it.
        let highest = |s: &[Skimming]| s.iter().map(|k| k.nose).fold(0.0, f64::max);
        let stepped = away.iter().position(|s| s.planes > 0.99).unwrap();
        println!("{:?} {:?}", away[stepped], highest(&away[stepped - 240..stepped]));
        assert!((12.0..18.0).contains(&away[stepped].speed) && away[stepped].floats > 0.25);
        assert!(highest(&away[stepped - 240..stepped]) > away[stepped].nose + 0.01);
        // It leaves the water for good as its wing takes all of it: 13.1 kN over 16.2 m² at a lift coefficient of 1.1 to 1.6 is
        // 22 to 27 m/s of air, and the wind is 4 of them.
        let last = away.iter().rposition(|s| s.floats > 0.01).unwrap();
        println!("{:?} {:?}", away[last], away.last().unwrap());
        assert!((18.0..28.0).contains(&away[last].speed) && away.last().unwrap().keel > 5.0);
        // Down again: it runs on, upright, and floats where it began.
        let down = seconds(true, 60);
        let touches = down.iter().position(|s| s.floats > 0.01).unwrap();
        let rest = *down.last().unwrap();
        println!("{:?} {rest:?}", down[touches]);
        assert!(down[touches..].iter().all(|s| (-0.02..0.25).contains(&s.nose)));
        assert!(rest.speed < 5.0 && rest.keel < -0.3 && (rest.floats - 1.0).abs() < 0.3);
    }
}
