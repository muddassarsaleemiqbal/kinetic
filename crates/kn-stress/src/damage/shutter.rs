//! Bench 7's roller shutter (`docs/decisions.md` §1030): a door of steel laths, 4 m wide and 3.8 m high, that winds itself on a barrel, and two springs in that barrel that carry most of it.
//!
//! - **It is balanced.** Shut, all its laths hang; open, they lie on the barrel and hardly any do. The springs wind up as it comes down and give the most when it hangs the most, so one hand lifts 200 kg. They
//!   are [`kn_suspension::wound::Wound`]: some 9,500 openings, two years of a dozen a day, and one breaks, most likely with the door shut, wound the farthest.
//! - **With one broken** a hand cannot hold it, and up in the air it comes down; its catch, a pawl that its barrel's speed throws out, stops it within a hand's breadth or two if it has one.
//! - **Its motor** drives through a worm, which nothing turns backwards. What it comes down on it presses with all that the motor has, unless the rubber on its edge has a switch in it (EN 12453: no more than 400 N).
//! - **The wind** bends its laths until their ends leave the guides, and long before that rubs them so hard on the guides that the motor stands.

use core::f64::consts::PI;

use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
use kn_suspension::wound::Wound;
use kn_units::{Meters, NewtonMeters, Seconds};

const DT: f64 = 1.0 / 240.0;
const G: f64 = 9.806_65;
/// The door: its width, its height and its laths' height and thickness, m; a square metre's mass and its bottom rail's, kg.
const WIDE: f64 = 4.0;
const TALL: f64 = 3.8;
const LATH: (f64, f64) = (0.077, 0.014);
const CURTAIN: f64 = 12.0;
const RAIL: f64 = 20.0;
/// Its barrel: its radius, m, and its turning mass, kg·m².
const BARREL: (f64, f64) = (0.15, 0.70);
/// A spring's wire and coil, m, its coils, and how many turns it is wound up by with the door open.
const SPRING: (f64, f64, f64) = (0.0125, 0.080, 170.0);
const WOUND: f64 = 0.80;
/// The motor at the barrel: how fast it takes the door, m/s, and the torque it stalls at, N·m.
const MOTOR: (f64, f64) = (0.18, 200.0);
/// What two arms lift or pull down with, N.
const ARMS: f64 = 350.0;
/// The rub of its guides and bearings, N, and the share of the wind's push that they rub with.
const RUBS: (f64, f64) = (115.0, 0.3);
/// The catch: the barrel's speed that throws its pawl out, rad/s, and the torque it slips at, N·m.
const CATCH: (f64, f64) = (5.0, 1_100.0);
/// The edge: its rubber's stiffness, N/m, how far it goes, m, how far shuts its switch, and how long the motor takes to turn round, s.
const EDGE: (f64, f64, f64, f64) = (4.0e3, 0.035, 0.008, 0.10);
/// What lies under it: how high it stands, m, how stiff it is, N/m, and what damps it, N·s/m.
const UNDER: (f64, f64, f64) = (0.45, 6.0e4, 1.5e3);
/// Its laths' stiffness across the opening, m⁴ a metre of door, and how deep their ends sit in the guides, m.
const LATHS: (f64, f64) = (3.7e-8, 0.05);
const YOUNG: f64 = 2.1e11;
/// Its openings in a day.
const DAILY: f64 = 12.0;

/// What works it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Worked {
    /// Its motor.
    #[default]
    Motor,
    /// A person's arms.
    Hand,
}

/// What it shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ShutterReading {
    /// Time, s.
    pub time: f64,
    /// How high its edge is, m, and how fast it goes, m/s.
    pub edge: (f64, f64),
    /// What hangs of it, N, and what its springs lift with, N.
    pub hangs: f64,
    /// See `hangs`.
    pub lifts: f64,
    /// What works it pulls with, N, up positive, as a share of the most it has.
    pub pulls: (f64, f64),
    /// What it presses on what lies under it with, N, and the most it has.
    pub presses: (f64, f64),
    /// The fastest it has struck, m/s.
    pub struck: f64,
    /// Whether its catch has caught it.
    pub caught: bool,
    /// Whether the wind has it out of its guides, and how far its middle is blown in, m.
    pub blown: (bool, f64),
    /// The share of their lives its springs have gone through.
    pub worn: f64,
}

/// The shutter.
pub struct Shutter {
    world: World,
    spring: Wound,
    /// How many of its two springs are whole.
    pub springs: u8,
    /// What works it, and which way: 1 up, -1 down, 0 stopped or let go.
    pub worked: Worked,
    /// See `worked`.
    pub lever: f64,
    /// Whether it has its catch, the switch in its edge, and somebody or something under it.
    pub catch: bool,
    /// See `catch`.
    pub edge: bool,
    /// See `catch`.
    pub under: bool,
    /// The wind on it, m/s.
    pub wind: f64,
    /// How high it is open, m, and how fast it goes, m/s.
    open: f64,
    speed: f64,
    /// How long since its edge's switch shut.
    since: Option<f64>,
    reading: ShutterReading,
}

impl Shutter {
    /// It shut, new, with its catch and its edge's switch, its motor off. `None` if the world will not take its posts.
    #[must_use]
    pub fn new() -> Option<Self> {
        let mut world = World::new(Settings { step: Seconds::new(DT), ..Settings::default() });
        let mut fixed = |size: DVec3, at: DVec3, material: Material| {
            world.add_body(&BodyDesc::fixed(Shape::cuboid(size), material, Pose::at(at))).ok()
        };
        fixed(DVec3::new(16.0, 1.0, 12.0), DVec3::Y * -0.5, Material::CONCRETE)?;
        for x in [-1.0, 1.0] {
            let post = DVec3::new(0.10, TALL + 0.6, 0.12);
            fixed(post, DVec3::new(x * (0.5 * WIDE + 0.06), 0.5 * post.y, 0.0), Material::STEEL)?;
        }
        let (wire, coil, coils) = SPRING;
        let spring = Wound { wire: Meters::new(wire), coil: Meters::new(coil), coils };
        let mut out = Self {
            world,
            spring,
            springs: 2,
            worked: Worked::Motor,
            lever: 0.0,
            catch: true,
            edge: true,
            under: false,
            wind: 0.0,
            open: 0.0,
            speed: 0.0,
            since: None,
            reading: ShutterReading::default(),
        };
        out.read(0.0, 0.0);
        Some(out)
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> ShutterReading {
        self.reading
    }

    /// The radius its laths leave the barrel at, `open` metres of them on it, m, and the turns the barrel has made since it was shut.
    fn wraps(open: f64) -> (f64, f64) {
        let (own, _) = BARREL;
        let out = det::sqrt(own * own + LATH.1 * open.max(0.0) / PI);
        // Each turn lays a lath's thickness more on it.
        (out, (out - own) / LATH.1)
    }

    /// What its whole springs turn the barrel with, `open` metres up, N·m.
    fn wound(&self, open: f64) -> f64 {
        let left = WOUND + Self::wraps(TALL).1 - Self::wraps(open).1;
        f64::from(self.springs) * self.spring.rate().value() * 2.0 * PI * left.max(0.0)
    }

    /// The wind's push on a square metre, Pa.
    fn blows(&self) -> f64 {
        0.5 * 1.25 * self.wind * self.wind
    }

    /// Breaks one of its springs.
    pub const fn snap(&mut self) {
        self.springs = self.springs.saturating_sub(1);
    }

    /// Fits new springs, a new catch and a straight curtain.
    pub fn mend(&mut self) {
        self.springs = 2;
        self.reading = ShutterReading { time: self.reading.time, ..ShutterReading::default() };
    }

    /// Half a year goes by at a dozen openings a day; whether that has broken a spring.
    pub fn half_year(&mut self) -> bool {
        let each = |open: f64| {
            let left = WOUND + Self::wraps(TALL).1 - Self::wraps(open).1;
            NewtonMeters::new(self.spring.rate().value() * 2.0 * PI * left)
        };
        self.reading.worn += 0.5 * 365.0 * DAILY / self.spring.lasts(each(TALL), each(0.0));
        let breaks = self.reading.worn >= 1.0 && self.springs > 1;
        if breaks {
            self.snap();
        }
        breaks
    }

    /// What pushes back on its edge, N, and how much more for each metre a second.
    fn pressed(&self) -> (f64, f64) {
        let (stands, stiff, damps) = UNDER;
        let onto = if self.under { stands } else { 0.0 };
        let into = onto - self.open;
        if into <= 0.0 {
            return (0.0, 0.0);
        }
        let (rubber, soft, ..) = EDGE;
        // The rubber gives until it is flat, and then what is under it does.
        let hard = (into - soft).max(0.0);
        (rubber * into.min(soft) + stiff * hard, if hard > 0.0 { damps } else { 60.0 })
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let (radius, _) = Self::wraps(self.open);
        let hangs = (CURTAIN * WIDE * (TALL - self.open) + RAIL).max(RAIL);
        let mass = hangs + BARREL.1 / (radius * radius) + CURTAIN * WIDE * self.open;
        let lifts = self.wound(self.open) / radius;
        let (back, eases) = self.pressed();
        let push = self.blows() * WIDE * (TALL - self.open).max(0.0);
        let rubs = RUBS.0 + RUBS.1 * push;
        let free = lifts - G * hangs + back;
        // The switch in its edge turns the motor round.
        let (_, _, shuts, turns) = EDGE;
        let into = if self.under { UNDER.0 } else { 0.0 } - self.open;
        if self.edge && self.under && self.worked == Worked::Motor && self.lever < 0.0 && into > shuts {
            self.since.get_or_insert(0.0);
        }
        if let Some(since) = &mut self.since {
            *since += DT;
            if *since > turns {
                (self.lever, self.since) = (1.0, None);
            }
        }
        // The most either way that works it, and the speed it would go at.
        let (goal, most) = match self.worked {
            Worked::Motor => (MOTOR.0 * self.lever, MOTOR.1 / radius),
            Worked::Hand => (0.5 * self.lever, if self.lever == 0.0 { 0.0 } else { ARMS }),
        };
        let needs = mass * (goal - self.speed) / DT - free + eases * self.speed;
        // A worm lets nothing turn it: it holds with all it takes against what would drive it on.
        let holds = self.worked == Worked::Motor && (self.lever == 0.0 || needs * self.lever < 0.0);
        let mut pulls = if holds { needs } else { needs.clamp(-most, most) };
        let mut speed = self.speed + (free + pulls - eases * self.speed) * DT / mass;
        // The guides rub against its way, and hold it where it stands if they can.
        let slows = rubs * DT / mass;
        if !holds {
            speed = if speed.abs() <= slows { 0.0 } else { speed - slows * speed.signum() };
        }
        self.reading.caught |= self.catch && -speed / radius > CATCH.0;
        if self.reading.caught && speed < 0.0 {
            let stops = CATCH.1 / radius * DT / mass;
            speed = (speed + stops).min(0.0);
            pulls = pulls.min(most);
        }
        let before = self.speed;
        self.speed = speed;
        self.open += speed * DT;
        if self.open < 0.0 || self.open > TALL {
            self.reading.struck = self.reading.struck.max(-before);
            (self.open, self.speed) = (self.open.clamp(0.0, TALL), 0.0);
        }
        self.world.step();
        self.reading.time += DT;
        self.read(pulls, most);
    }

    fn read(&mut self, pulls: f64, most: f64) {
        let (radius, _) = Self::wraps(self.open);
        let presses = self.pressed().0;
        let (stiff, deep) = LATHS;
        // A lath bends as a beam between its guides, and its ends come in by `8 f² / 3 w` in all.
        let four = WIDE * WIDE * WIDE * WIDE;
        let bends = 5.0 * self.blows() * four / (384.0 * YOUNG * stiff);
        let lifts = self.wound(self.open) / radius;
        let r = &mut self.reading;
        r.blown = (r.blown.0 || 8.0 * bends * bends / (3.0 * WIDE) > 2.0 * deep, bends);
        r.edge = (self.open, self.speed);
        r.hangs = G * (CURTAIN * WIDE * (TALL - self.open) + RAIL);
        r.presses = (presses, r.presses.1.max(if self.under { presses } else { 0.0 }));
        r.pulls = (pulls, if most > 0.0 { (pulls / most).abs() } else { 0.0 });
        r.lifts = lifts;
    }

    /// One 60 fps frame of four steps.
    pub fn frame(&mut self) {
        (0..4).for_each(|_| self.step());
    }

    /// Runs `seconds` more.
    pub fn run(&mut self, seconds: f64) {
        let end = self.reading.time + seconds;
        while self.reading.time < end - 0.5 * DT {
            self.step();
        }
    }

    /// How far its barrel has turned since it was shut, rad, and how fast it turns.
    #[must_use]
    pub fn barrel(&self) -> (f64, f64) {
        let (radius, turns) = Self::wraps(self.open);
        (2.0 * PI * turns, self.speed / radius)
    }

    /// Where its barrel's axis is, and how long the barrel is, m.
    #[must_use]
    pub const fn axis() -> (DVec3, f64) {
        (DVec3::new(0.0, TALL + 0.35, 0.0), WIDE)
    }

    /// Its laths, hanging and wound, its rail and what lies under it, size and place.
    #[must_use]
    pub fn parts(&self) -> Vec<(DVec3, Pose)> {
        let (axis, _) = Self::axis();
        let (radius, _) = Self::wraps(self.open);
        let (high, thick) = LATH;
        let size = DVec3::new(WIDE, 0.97 * high, thick);
        let mut out = Vec::new();
        // The laths leave the barrel at its front and hang from there.
        let hangs = axis.y - self.open;
        let (gone, blown) = self.reading.blown;
        for n in 0..56u32 {
            let along = high * (f64::from(n) + 0.5);
            if along <= hangs {
                let share = along / hangs.max(high);
                let belly = blown * det::sin(PI * share).max(0.0) * if gone { 2.0 } else { 0.25 };
                let at = DVec3::new(0.0, self.open + along, axis.z + radius - belly);
                out.push((size, Pose::at(at)));
            } else {
                // On the barrel: back along the spiral from where it leaves.
                let on = (self.open - (along - hangs)).max(0.0);
                let (r, turns) = Self::wraps(on);
                let back = 2.0 * PI * (Self::wraps(self.open).1 - turns);
                let (s, c) = det::sin_cos(back);
                let at = axis + DVec3::new(0.0, r * s, r * c);
                out.push((size, Pose::new(at, DQuat::from_rotation_x(-back))));
            }
        }
        out.push((DVec3::new(WIDE, 0.07, 0.05), Pose::at(DVec3::new(0.0, self.open + 0.03, axis.z + radius))));
        let stands = if self.under { UNDER.0 } else { 1e-3 };
        out.push((DVec3::new(0.5, stands, 0.5), Pose::at(DVec3::new(0.6, 0.5 * stands, axis.z + radius))));
        out
    }
}

#[cfg(test)]
mod tests;
