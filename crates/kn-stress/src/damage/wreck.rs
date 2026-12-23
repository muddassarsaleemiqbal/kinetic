//! What comes after a crash (`damage-wear-impacts.md` §6.1, §7.1): the crash rig's car with a diesel engine running in it on all
//! its circuits ([`TroubledEngine`]). As its front folds against the wall it reaches, one after another, the radiator, the
//! belt, the fuel line and the oil line at the turbocharger, and each is then a hole in that circuit and nothing more:
//!
//! - Before any of them it presses on the radiator's bottom hose, which narrows and is then cut ([`squashed`]).
//! - The radiator's lets the coolant out, and an engine left running boils what is left, then its pistons grip.
//! - The fuel line's sprays what the electric lift pump gives for as long as the key is on, and the engine dies for want of it.
//! - The oil line's drips on the turbine's housing, as hot as the engine was driven hard: past [`Fuel::dripping`] it lights,
//!   and lights the diesel beside it, the plastics round it and a front tyre. Turning the key off stops the pump and
//!   starves the fire.
//! - A fire under the bonnet burns its rubber hoses: the fuel's, the radiator's and the oil's ([`Hose`]). Each that has lost a third of its
//!   rubber lets go, and the fuel's then feeds what burnt it.

use core::f64::consts::PI;

use kn_couple_fire::{Blaze, Burning, Puddle};
use kn_couple_impact::squashed;
use kn_couple_machines::EngineWreck;
use kn_fire::{Fuel, Solid, Spill, Stuff};
use kn_math::{DQuat, DVec3};
use kn_physics::{Pose, World};
use kn_units::{Kelvin, Kilograms, Seconds, SquareMeters};

use super::crash::{CrashRig, Impact};
use super::yard::{Part, YardPart};
use crate::machines::trouble::{TroubleReading, TroubledEngine};

/// How deep behind the front's tip the radiator, the belt, the fuel line and the oil line sit, m (estimates; the
/// radiator's as the crash rig has it), and the holes, m²: the radiator's torn tubes, an 8 mm line sheared, a 6 mm one.
const DEPTHS: [f64; 4] = [0.15, 0.22, 0.42, 0.55];
const HOLES: [f64; 3] = [50e-6, 50e-6, 28e-6];
/// Where the radiator's bottom hose sits behind the front's tip, and its outside, m (estimates).
const BOTTOM: (f64, f64) = (0.035, 0.045);
/// The dynamometer torque it is driven at before the crash: gently, on a motorway, up a mountain, N·m.
pub const DRIVEN: [f64; 3] = [100.0, 250.0, 400.0];
/// How long it runs before the crash, s: enough for its boost; its housing is then taken as heated through.
const RAN: f64 = 12.0;
/// The road under the car, m: the crash rig's car hangs on its slider at 2 m, its floor at 1.2 m.
const ROAD: f64 = 0.92;
const SLIDER: f64 = 2.0;
/// Where the turbocharger, the wheels and the bumper stand from the car's middle, m.
const TURBO: DVec3 = DVec3::new(1.45, 0.0, 0.3);
const WHEELS: [[f64; 2]; 4] = [[1.35, -0.72], [1.35, 0.72], [-1.35, -0.72], [-1.35, 0.72]];
const BUMPER: DVec3 = DVec3::new(2.15, -0.45, 0.0);
const WHEEL: f64 = 0.62;
/// The rubber hoses under the bonnet, each where it runs from the car's middle and its size, m: the fuel's, the radiator's, the oil's; how much
/// rubber each has, kg, and its face, m² (estimates); and the share it bursts at when that has burnt.
const HOSES: [(DVec3, DVec3); 3] = [
    (DVec3::new(1.2, 0.62, 0.15), DVec3::new(0.5, 0.025, 0.025)),
    (DVec3::new(1.65, 0.72, 0.1), DVec3::new(0.4, 0.05, 0.05)),
    (DVec3::new(1.3, 0.55, 0.36), DVec3::new(0.35, 0.03, 0.03)),
];
const RUBBER: [(f64, f64); 3] = [(0.12, 0.04), (0.3, 0.07), (0.12, 0.035)];
const BURST: f64 = 1.0 / 3.0;
/// How thick coolant lies, m.
const FILM: f64 = 2e-3;
const DT: Seconds = Seconds::new(1.0 / 60.0);

/// Where the hoses stand among what burns: past the wheels and the bumper.
const HOSE: usize = WHEELS.len() + 1;
/// Where the drawn parts' ids start: the wheels, the bumper, the wall, the puddles, the flames.
const WHEEL_ID: usize = 0;
const BUMPER_ID: usize = 4;
const WALL_ID: usize = 5;
const PUDDLE_ID: usize = 10;
const FLAME_ID: usize = 20;
const HOSE_ID: usize = 40;

/// What the rig's readouts show.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WreckReading {
    /// Time since it was built, s.
    pub time: f64,
    /// The crash.
    pub impact: Impact,
    /// What it broke: the radiator, the belt, the fuel line, the oil line.
    pub broken: [bool; 4],
    /// The engine.
    pub engine: TroubleReading,
    /// The turbine's housing, °C.
    pub housing: f64,
    /// The diesel's and the oil's puddles: area, m², what runs in, g/s, and whether it burns.
    pub puddles: [(f64, f64, bool); 2],
    /// Tyres burning, and whether the bumper and what is under the bonnet does.
    pub burning: (usize, bool),
    /// Which of its hoses have burnt through: the fuel's, the radiator's, the oil's.
    pub hoses: [bool; 3],
    /// The share of the radiator's bottom hose's bore that is open, and whether it is cut.
    pub pinched: (f64, bool),
    /// All the heat it gives, MW.
    pub heat: f64,
}

/// The car, its engine and what burns.
pub struct Wreck {
    rig: CrashRig,
    engine: TroubledEngine,
    blaze: Blaze,
    /// The coolant the engine was filled with, litres.
    filled: f64,
    frames: u32,
    /// Whether every network has settled in every step.
    pub settled: bool,
    /// Whether foam lies on the puddles.
    pub foamed: bool,
    /// Whether somebody left the turbocharger's oil line loose: it drips on the housing with no crash at all.
    pub loose: bool,
}

/// The wall `wall` m along the car's way and the road it stands on: which, of what, size and middle, m.
fn stage(wall: f64) -> [(usize, Part, DVec3, DVec3); 2] {
    [
        (WALL_ID, Part::Wall, DVec3::new(0.4, 2.6, 4.0), DVec3::new(wall + 0.2, ROAD + 1.3, 0.0)),
        (WALL_ID + 1, Part::Road, DVec3::new(24.0, 0.2, 14.0), DVec3::new(0.0, ROAD - 0.1, 0.0)),
    ]
}

impl CrashRig {
    /// What stands round the crash that its world does not hold, to draw: the wall, the road and the car's wheels.
    #[must_use]
    pub fn parts(&self) -> Vec<YardPart> {
        let post = self.post(WALL_ID, ROAD);
        let mut out: Vec<YardPart> = stage(self.wall())
            .into_iter()
            .filter(|(id, ..)| post.is_none() || *id != WALL_ID)
            .map(|(id, part, size, at)| YardPart { id, part, round: false, size, pose: Pose::at(at) })
            .collect();
        out.extend(post);
        out.extend(self.front());
        if let Some(car) = self.car() {
            let across = car.rotation * DQuat::from_rotation_y(0.5 * PI);
            for (k, [x, z]) in WHEELS.into_iter().enumerate() {
                let hub = DVec3::new(x, ROAD + 0.5 * WHEEL - SLIDER, z);
                let pose = Pose::new(car.position + car.rotation * hub, across);
                let size = DVec3::new(0.2, WHEEL, WHEEL);
                out.push(YardPart { id: WHEEL_ID + k, part: Part::Rubber, round: true, size, pose });
            }
        }
        out
    }
}

impl Wreck {
    /// The car short of the wall at `speed` km/h, its engine as hot as `driven` N·m made it. `None` if a part cannot be
    /// built.
    #[must_use]
    pub fn new(speed: f64, driven: f64) -> Option<Self> {
        let mut engine = TroubledEngine::new()?;
        engine.turn_key();
        let mut settled = engine.run(3.0);
        engine.set_load(driven);
        settled &= engine.run(RAN);
        engine.heat_through();
        let mut blaze = Blaze::windy(DVec3::X * -1.5);
        let ambient = Kelvin::STANDARD_AMBIENT;
        let spill = |fuel| Puddle::new(DVec3::ZERO, Spill::new(fuel, None));
        blaze.puddles = vec![spill(Fuel::DIESEL), spill(Fuel::HYDRAULIC_OIL)];
        let tyre = Solid::new(Stuff::RUBBER, Kilograms::new(8.0), SquareMeters::new(1.0), ambient);
        let plastics = Solid::new(Stuff::PLASTIC, Kilograms::new(14.0), SquareMeters::new(1.8), ambient);
        let hoses = RUBBER
            .map(|(mass, face)| Solid::new(Stuff::RUBBER, Kilograms::new(mass), SquareMeters::new(face), ambient));
        let all = [tyre; 4].into_iter().chain([plastics]).chain(hoses);
        blaze.things = all.map(|s| Burning::new(DVec3::ZERO, s)).collect();
        let filled = engine.reading().coolant.0;
        let mut out =
            Self { rig: CrashRig::new(speed), engine, blaze, filled, frames: 0, settled, foamed: false, loose: false };
        out.place();
        Some(out)
    }

    /// The world, to draw: the car.
    #[must_use]
    pub const fn world(&self) -> &World {
        self.rig.world()
    }

    /// The engine, to draw.
    #[must_use]
    pub const fn engine(&self) -> &TroubledEngine {
        &self.engine
    }

    /// Turns the engine's key.
    pub fn turn_key(&mut self) {
        self.engine.turn_key();
    }

    /// The car's middle on the road's level.
    fn middle(&self) -> DVec3 {
        let car = self.rig.car().map_or(DVec3::ZERO, |p| p.position);
        DVec3::new(car.x, ROAD, car.z)
    }

    /// Puts what burns where the car is.
    fn place(&mut self) {
        let at = self.middle();
        let on_road = [DVec3::new(TURBO.x, 0.01, 0.0), DVec3::new(TURBO.x, 0.01, TURBO.z)];
        for (p, off) in self.blaze.puddles.iter_mut().zip(on_road) {
            p.at = at + off;
        }
        let wheels = WHEELS.map(|[x, z]| DVec3::new(x, 0.5 * WHEEL, z));
        let hoses = HOSES.map(|(off, _)| off);
        for (t, off) in self.blaze.things.iter_mut().zip(wheels.into_iter().chain([BUMPER]).chain(hoses)) {
            t.at = at + DVec3::Y * if off == BUMPER { 0.6 } else { 0.0 } + off;
        }
    }

    /// Which hoses have burnt through.
    fn burnt(&self) -> [bool; 3] {
        let mut out = [false; 3];
        for ((out, t), (mass, _)) in out.iter_mut().zip(self.blaze.things.iter().skip(HOSE)).zip(RUBBER) {
            *out = t.solid.mass.value() < (1.0 - BURST) * mass;
        }
        out
    }

    /// The share of the bottom hose's bore left with the front folded `folded` m, and whether it is cut.
    fn pressed(folded: f64) -> (f64, bool) {
        squashed((folded - BOTTOM.0) / BOTTOM.1)
    }

    /// What the front has reached, folded `folded` m.
    fn reached(folded: f64) -> [bool; 4] {
        DEPTHS.map(|d| folded >= d)
    }

    /// One 60 fps frame.
    pub fn frame(&mut self) {
        self.rig.frame();
        let folded = self.rig.impact().map_or(0.0, |i| i.crushed);
        if folded > 0.0 {
            // The wheels stand: nothing is left for it to pull.
            self.engine.set_load(0.0);
        }
        let [radiator, belt, line, feed] = Self::reached(folded);
        let [fuel, water, oil] = self.burnt();
        let hole = |on: bool, area: f64| SquareMeters::new(if on { area } else { 0.0 });
        let [torn, sheared, small] = HOLES;
        let (open, cut) = Self::pressed(folded);
        self.engine.wreck(&EngineWreck {
            radiator: hole(radiator || water || cut, torn),
            hose: open,
            belt,
            line: hole(line || fuel, sheared),
            feed: hole(feed || oil || self.loose, small),
        });
        self.settled &= self.engine.run(DT.value());
        let housing = self.engine.housing();
        for (p, leak) in self.blaze.puddles.iter_mut().zip(self.engine.spills()) {
            p.leak = leak;
            p.surface = if leak.value() > 1e-6 { housing } else { Kelvin::STANDARD_AMBIENT };
            p.foam = if self.foamed { 1.0 } else { 0.0 };
        }
        self.place();
        self.blaze.step(&mut [], DT);
        self.frames += 1;
    }

    /// What the readouts show; `None` if the car could not be built.
    #[must_use]
    pub fn reading(&self) -> Option<WreckReading> {
        let impact = self.rig.impact()?;
        let b = &self.blaze;
        let puddle = |k: usize| {
            b.puddles.get(k).map_or((0.0, 0.0, false), |p| (p.spill.area().value(), 1e3 * p.leak.value(), p.burning))
        };
        let burns = |k: &usize| b.things.get(*k).is_some_and(|t| t.solid.burns());
        Some(WreckReading {
            time: f64::from(self.frames) * DT.value(),
            impact,
            broken: Self::reached(impact.crushed),
            engine: self.engine.reading(),
            housing: self.engine.housing().value() - 273.15,
            puddles: [puddle(0), puddle(1)],
            burning: ((0..WHEELS.len()).filter(burns).count(), burns(&WHEELS.len())),
            hoses: self.burnt(),
            pinched: Self::pressed(impact.crushed),
            heat: b.heat().value() / 1e6,
        })
    }

    /// Everything the world does not hold: the road, the wall, the wheels, the bumper, the puddles and the flames.
    #[must_use]
    pub fn parts(&self) -> Vec<YardPart> {
        let at = self.middle();
        let mut out = self.rig.front();
        let mut put = |id, part, round, size, pose| out.push(YardPart { id, part, round, size, pose });
        for (id, part, size, at) in stage(self.rig.wall()) {
            put(id, part, false, size, Pose::at(at));
        }
        let across = DQuat::from_rotation_y(0.5 * PI);
        for (k, t) in self.blaze.things.iter().enumerate() {
            let burnt = t.solid.mass.value() <= 0.0;
            if k < WHEELS.len() {
                let part = if burnt { Part::Char } else { Part::Rubber };
                let size = DVec3::new(0.2, WHEEL, WHEEL);
                put(WHEEL_ID + k, part, true, size, Pose { position: t.at, rotation: across });
            } else if k >= HOSE {
                let size = HOSES.get(k - HOSE).map_or(DVec3::ZERO, |(_, size)| *size);
                let part = if burnt || t.solid.burns() { Part::Char } else { Part::Rubber };
                put(HOSE_ID + k - HOSE, part, false, size, Pose::at(t.at));
            } else if !burnt {
                // It is pushed in with the front.
                let folded = self.rig.impact().map_or(0.0, |i| i.crushed);
                let place = t.at + DVec3::X * (0.77 - folded).max(0.0);
                put(BUMPER_ID, Part::Plastic, false, DVec3::new(0.12, 0.45, 1.6), Pose::at(place));
            }
        }
        let flat = DQuat::from_rotation_z(0.5 * PI);
        let lost = 1e-3 * (self.filled - self.engine.reading().coolant.0).max(0.0);
        let mut puddle = |id, part, area: f64, at: DVec3, thick: f64| {
            if area > 1e-4 {
                let wide = 2.0 * libm::sqrt(area / PI);
                put(id, part, true, DVec3::new(thick, wide, wide), Pose { position: at, rotation: flat });
            }
        };
        // Each a little thinner than the last, so that where they lie over each other the last does not fight it.
        puddle(PUDDLE_ID, Part::Coolant, lost / FILM, at + DVec3::new(1.9, 0.0, 0.0), 0.012);
        for (k, p) in self.blaze.puddles.iter().enumerate() {
            let part =
                if self.foamed { Part::Foam } else { [Part::Diesel, Part::Oil].get(k).copied().unwrap_or(Part::Oil) };
            let thick = if self.foamed { 0.08 } else { 0.018 } + if k == 0 { 0.0 } else { 0.008 };
            puddle(PUDDLE_ID + 1 + k, part, p.spill.area().value(), p.at - DVec3::Y * 0.01, thick);
        }
        for (k, f) in self.blaze.flames() {
            let along = f.tip() - f.base;
            let long = along.length().max(0.2);
            let wide = f.plume.diameter.clamp(0.1, 4.0);
            let turn = DQuat::from_rotation_arc(DVec3::X, along.normalize_or(DVec3::Y));
            let pose = Pose { position: f.base + along * 0.5, rotation: turn };
            put(FLAME_ID + k, Part::Flame, true, DVec3::new(long, wide, wide), pose);
        }
        out
    }
}

#[cfg(test)]
mod tests;
