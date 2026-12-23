//! Bench 7's food tanker (`docs/decisions.md` §1018): a barrel of 30 m³ in 4 mm of stainless steel that is pumped out, or steamed and hosed down, with its vent open or shut.
//!
//! - **Its air** is a gas in the room that the milk leaves, at the wall's temperature. Pumped out with a bag over the vent it thins by as much as the room grows; open, a hole of 80 mm lets in all that the
//!   pump takes for some pascals. A vacuum valve opens at 3 kPa and does the same.
//! - **Steamed**, it is full of steam at one atmosphere and little air. Shut then, it cools, the steam turns to water and leaves next to nothing: in air that takes most of an hour, and under a hose, whose water takes a hundred times as much
//!   heat from the wall, a quarter of a minute.
//! - **Its shell** is [`kn_structure::Shell`]: it holds half an atmosphere while it is round and half of that with a dent of three times its wall, and once it folds it is flat within a tenth of a second.

use kn_atmo::moist::saturation_pressure;
use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
use kn_structure::{Folded, Shell};
use kn_units::{Kelvin, KilogramsPerCubicMeter, Meters, Pascals, Seconds};

const DT: f64 = 1.0 / 240.0;
/// The barrel: its diameter, its length, how far apart its rings are and its wall, m; its room, m³.
const ACROSS: f64 = 2.2;
const LONG: f64 = 7.9;
const RINGS: f64 = LONG / 3.0;
const WALL: f64 = 0.004;
const ROOM: f64 = 0.25 * core::f64::consts::PI * ACROSS * ACROSS * LONG;
/// Stainless steel 1.4301: its stiffness, yield strength, density and heat (EN 10088-1 and -2).
const STEEL: (f64, f64, f64, f64) = (2.0e11, 2.1e8, 7_900.0, 500.0);
/// How far out of round it was built, and what a knock adds, m.
const BUILT: f64 = 0.002;
const KNOCK: f64 = 0.010;
/// The outside: its pressure, Pa, and temperature, K.
const AIR: (f64, f64) = (101_325.0, 288.15);
/// Gas constants of dry air and of steam, J/(kg·K), and what steam gives as it turns to water, J/kg.
const GASES: (f64, f64) = (287.05, 461.5);
const LATENT: f64 = 2.26e6;
/// What the wall loses to still air and to water running over it, W/(m²·K) (Incropera, 6th ed., table 1.1 and section 10.9's films: the ranges' middles).
const LOSES: (f64, f64) = (9.0, 900.0);
/// The pump's flow, m³/s, a thousand litres a minute, and the suction it gives up at, Pa.
const PUMP: (f64, f64) = (1.0 / 60.0, 7.0e4);
/// The vent's opening and the vacuum valve's, m², the share of it that flows, and what the valve opens at, Pa.
const VENT: f64 = 5.0e-3;
const VALVE: (f64, f64) = (3.3e-3, 3_000.0);
const FLOWS: f64 = 0.6;
/// How it is drawn: its rings along it and its staves round them, and into how many lobes it falls.
const DRAWN: (u32, u32) = (9, 36);
const LOBES: f64 = 3.0;

/// What it shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BarrelReading {
    /// Time, s.
    pub time: f64,
    /// The pressure in it, Pa.
    pub inside: f64,
    /// How much more is outside, Pa, the most that has been, and what folds it as it is.
    pub over: (f64, f64),
    /// See `over`.
    pub folds: f64,
    /// The milk left, m³.
    pub milk: f64,
    /// Its wall's temperature, °C.
    pub celsius: f64,
    /// The share of its room that is gone.
    pub lost: f64,
}

/// The tanker's barrel.
pub struct Barrel {
    world: World,
    shell: Shell,
    folded: Folded,
    milk: f64,
    /// The air and the steam in it, kg, and its wall's temperature, K.
    gas: [f64; 2],
    wall: f64,
    /// Whether its vent is open, whether it has a vacuum valve, whether its pump runs and whether it is hosed down.
    pub open: bool,
    /// See `open`.
    pub valve: bool,
    /// See `open`.
    pub pumps: bool,
    /// See `open`.
    pub hosed: bool,
    reading: BarrelReading,
}

impl Barrel {
    /// One on its trestles with `milk` cubic metres in it, its vent open. `None` if the world will not take its floor.
    #[must_use]
    pub fn new(milk: f64) -> Option<Self> {
        let mut world = World::new(Settings { step: Seconds::new(DT), ..Settings::default() });
        let floor = Shape::cuboid(DVec3::new(30.0, 1.0, 20.0));
        world.add_body(&BodyDesc::fixed(floor, Material::CONCRETE, Pose::at(DVec3::Y * -0.5))).ok()?;
        for x in [-1.0, 1.0] {
            let size = DVec3::new(0.3, 0.7, 1.9);
            let at = DVec3::new(x * RINGS, 0.5 * size.y, 0.0);
            world.add_body(&BodyDesc::fixed(Shape::cuboid(size), Material::STEEL, Pose::at(at))).ok()?;
        }
        let (stiff, yields, dense, _) = STEEL;
        let steel = Shell::steel(Meters::new(ACROSS), Meters::new(WALL), Meters::new(RINGS));
        let shell = Shell {
            dent: Meters::new(BUILT),
            modulus: Pascals::new(stiff),
            yields: Pascals::new(yields),
            density: KilogramsPerCubicMeter::new(dense),
            ..steel
        };
        let (p, t) = AIR;
        let milk = milk.clamp(0.0, 0.98 * ROOM);
        let mut out = Self {
            world,
            shell,
            folded: Folded::default(),
            milk,
            gas: [p * (ROOM - milk) / (GASES.0 * t), 0.0],
            wall: t,
            open: true,
            valve: false,
            pumps: false,
            hosed: false,
            reading: BarrelReading::default(),
        };
        out.read();
        Some(out)
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> BarrelReading {
        self.reading
    }

    /// Knocks a dent into it.
    pub fn knock(&mut self) {
        self.shell.dent = Meters::new(self.shell.dent.value() + KNOCK);
        self.read();
    }

    /// How deep it is dented, m.
    #[must_use]
    pub const fn dent(&self) -> f64 {
        self.shell.dent.value()
    }

    /// Steams it out, its milk gone, until its wall is as hot as the steam and all but a twentieth of the air is out.
    pub fn steam(&mut self) {
        let (p, _) = AIR;
        let hot = 372.0;
        self.milk = 0.0;
        self.wall = hot;
        self.gas = [0.05 * p * ROOM / (GASES.0 * hot), 0.95 * p * ROOM / (GASES.1 * hot)];
        self.read();
    }

    /// The room its gas has, m³.
    fn room(&self) -> f64 {
        (ROOM * (1.0 - self.folded.lost()) - self.milk).max(0.01 * ROOM)
    }

    /// The pressure in it, Pa.
    fn inside(&self) -> f64 {
        let [air, steam] = self.gas;
        (air * GASES.0 + steam * GASES.1) * self.wall / self.room()
    }

    /// The steam its room holds at `kelvin`, kg.
    fn holds(&self, kelvin: f64) -> f64 {
        let presses = Kelvin::new(kelvin).map_or(0.0, |k| saturation_pressure(k).value());
        presses * self.room() / (GASES.1 * kelvin)
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let (outside, cool) = AIR;
        let over = outside - self.inside();
        // What a hole lets by: Bernoulli's speed for the difference, in or out.
        let through = |area: f64| {
            let dense = outside / (GASES.0 * cool);
            FLOWS * area * det::sqrt(2.0 * dense * over.abs()) * over.signum()
        };
        let mut comes = if self.open { through(VENT) } else { 0.0 };
        if self.valve && over > VALVE.1 {
            comes += through(VALVE.0);
        }
        // No more than makes the two pressures one.
        let evens = over * self.room() / (GASES.0 * self.wall);
        self.gas[0] = (self.gas[0] + (comes * DT).clamp(evens.min(0.0), evens.max(0.0))).max(0.0);
        if self.pumps && self.milk > 0.0 {
            let (flow, most) = PUMP;
            let takes = flow * det::sqrt((1.0 - over / most).clamp(0.0, 1.0));
            self.milk = (self.milk - takes * DT).max(0.0);
        }
        self.cool();
        // Its walls go faster than its gas can be followed in one step.
        for _ in 0..8 {
            let over = Pascals::new(outside - self.inside());
            self.folded.step(&self.shell, over, Seconds::new(DT / 8.0));
        }
        self.world.step();
        self.reading.time += DT;
        self.read();
    }

    /// Cools its wall to the air or the water outside, and turns to water what steam it no longer holds.
    fn cool(&mut self) {
        let round = core::f64::consts::PI * ACROSS * (LONG + 0.5 * ACROSS);
        let (still, wet) = LOSES;
        let away = if self.hosed { wet } else { still } * round * (self.wall - AIR.1);
        let own = round * WALL * STEEL.2 * STEEL.3;
        let before = self.holds(self.wall);
        // While it is full of steam, that gives back what it takes to cool: the slope of what the room holds.
        let gives = if self.gas[1] >= 0.999 * before {
            LATENT * (self.holds(self.wall + 0.5) - self.holds(self.wall - 0.5))
        } else {
            0.0
        };
        self.wall -= away * DT / (own + gives.max(0.0));
        self.gas[1] = self.gas[1].min(self.holds(self.wall));
    }

    fn read(&mut self) {
        let inside = self.inside();
        let over = AIR.0 - inside;
        self.reading = BarrelReading {
            time: self.reading.time,
            inside,
            over: (over, over.max(self.reading.over.1)),
            folds: if self.folded.began() { 0.0 } else { self.shell.folds().value() },
            milk: self.milk,
            celsius: self.wall - 273.15,
            lost: self.folded.lost(),
        };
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

    /// Its shell as staves, size and place: round, or fallen in between its rings as far as it is.
    #[must_use]
    pub fn parts(&self) -> Vec<(DVec3, Pose)> {
        let (rings, staves) = DRAWN;
        let step = core::f64::consts::TAU / f64::from(staves);
        let long = LONG / f64::from(rings);
        let mut out = Vec::new();
        for k in 0..rings {
            let along = (f64::from(k) + 0.5) / f64::from(rings);
            // Its dished ends hold it round, and it falls in most halfway between them.
            let deep = self.folded.into * det::sin(core::f64::consts::PI * along).max(0.0);
            let point = |angle: f64| {
                let (s, c) = det::sin_cos(angle);
                let lobe = 0.5 * (1.0 - det::cos(LOBES * (angle - core::f64::consts::FRAC_PI_2)));
                let r = 0.5 * ACROSS * (1.0 - deep * (0.25 + 0.75 * lobe));
                DVec3::new(0.0, r * s, r * c)
            };
            for n in 0..staves {
                let (a, b) = (point(step * f64::from(n)), point(step * f64::from(n + 1)));
                let turn = DQuat::from_rotation_arc(DVec3::Z, (b - a).normalize_or(DVec3::Z));
                let at = DVec3::new((along - 0.5) * LONG, 0.7 + 0.5 * ACROSS, 0.0) + 0.5 * (a + b);
                out.push((DVec3::new(0.99 * long, 0.02, (b - a).length() + 0.01), Pose::new(at, turn)));
            }
        }
        out
    }
}

#[cfg(test)]
mod tests;
