//! The lab's bench: picked and set by keys, built, and stepped for one frame's four steps every frame, each frame's
//! time kept for the panel. What a key does is [`Lab::act`], a plain function the tests drive.

use std::time::Instant;

use bevy::prelude::*;
use kn_stress::machines::air::SiteAir;
use kn_stress::machines::artic::Artic;
use kn_stress::machines::axle::Axle;
use kn_stress::machines::backhoe::Backhoe;
use kn_stress::machines::car::{CarRig, Gearing};
use kn_stress::machines::cells::CellLab;
use kn_stress::machines::cold::{ColdSettings, ColdStart, Help};
use kn_stress::machines::crank::CrankRig;
use kn_stress::machines::farm::{Farm, Sharing};
use kn_stress::machines::hoist::Hoist;
use kn_stress::machines::mounted::{Build, MountedEngine, Mounts};
use kn_stress::machines::mower::Mower;

use kn_stress::machines::chainsaw::Chainsaw;
use kn_stress::machines::elevator::Elevator;
use kn_stress::machines::express::Express;
use kn_stress::machines::helped::Helped;
use kn_stress::machines::hydro::split::SplitRig;
use kn_stress::machines::mowing::Mowing;
use kn_stress::machines::night::NightCab;
use kn_stress::machines::offroad::Offroad;
use kn_stress::machines::petrol::{Make, PetrolStand};
use kn_stress::machines::pto::{Limiter, PtoRig};
use kn_stress::machines::scenes::{MachineKind, MachineScene, Split};
use kn_stress::machines::scooter::Scooter;
use kn_stress::machines::searchlight::Searchlight;
use kn_stress::machines::split::SplitAxle;
use kn_stress::machines::splitter::Splitter;
use kn_stress::machines::standby::Standby;
use kn_stress::machines::starter::{Model, MotorStart};
use kn_stress::machines::tail_lift::TailLift;
use kn_stress::machines::tractor::Tractor;
use kn_stress::machines::trouble::{Trouble, TroubledEngine};
use kn_stress::machines::truck::TruckRig;
use kn_stress::machines::turbine::TestStand;
use kn_stress::machines::wagon::Pair;
use kn_stress::machines::water::WaterMain;
use kn_stress::machines::workshop::Workshop;
use kn_stress::machines::yard::Yard;

use crate::look::Drawn;

mod air;
mod elevator;
mod express;
mod helped;
mod hoist;
mod hydraulics;
mod motors;
mod mowing;
mod night;
mod offroad;
mod petrol;
mod scooter;
mod searchlight;
mod standby;
mod stations;
mod stepless;
mod truck;
mod turbine;
mod yard;
pub(crate) use stations::{DRIVE_STATIONS, ENGINE_STATIONS, MOTOR_STATIONS, STORAGE_STATIONS};
#[cfg(test)]
mod tests;

/// Frames the panel's averages and worsts run over.
const WINDOW: usize = 120;
/// Steps a beat: four at 240 Hz.
pub(crate) const STEPS: usize = 4;
/// Bench 4's dyno load at the box's output, N·m, and its step: about 380 N·m of engine torque in group 3, range 2,
/// stepped by a tenth.
const PLOUGH: f64 = 380.0 * 1.51 * 2.4;
/// The loader's there, N·m: its bucket in the bank, past what its converter turns against.
const BANK: f64 = 8000.0;
/// The largest scale a scene is built at here: M1 at 1× is already far over a frame (§311).
const LARGEST: usize = 8;

/// What a key asks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Act {
    /// A bench by its number.
    Bench(u8),
    /// The day a step colder or warmer, or the engine's mounts softer or stiffer (bench 1).
    Colder,
    Warmer,
    /// One battery or two (bench 1); the fuel tank's walk (bench 4).
    Batteries,
    /// A dispenser's nozzle in the filler, and out again (bench 4).
    Fill,
    /// The batteries' charge round 100, 75, 50 and 30 % (bench 1).
    Charge,
    /// Glow plugs on or off (bench 1).
    Glow,
    /// The engine's earth strap another year on salted roads, or new; the troubled engine's intake flap, the mower's shroud (bench 1).
    Strap,
    /// A load step off or on (benches 2 and 4).
    LoadDown,
    LoadUp,
    /// Synchronise the second set; open its breaker; droop or the load-share line (bench 2).
    Synchronise,
    /// Shut its breaker by hand, whatever the synchroscope says; cut its fuel or give it back; fail its
    /// exciter or mend it (bench 2).
    Force,
    Fuel,
    Excite,
    Open,
    Sharing,
    /// A group step up or down under load (bench 4).
    ShiftUp,
    ShiftDown,
    /// Open the hand throttle or shut it (bench 1's mounted engine), or run the troubled engine faster than time.
    Throttle,
    /// The next station (benches 1 to 5).
    NextStation,
    /// Turn the mounted engine's key (bench 1); start the motor (bench 3); engage or brake the PTO (bench 4); the cell lab's next duty, the rig's crank (bench 5).
    Start,
    /// Make the picked trouble happen (bench 1); jam the motor's shaft (bench 3) or the baler's rotor (bench 4), or free it.
    Jam,
    /// Lose a phase (bench 3).
    LosePhase,
    /// Disconnect the e-axle's pack, the next thing its inverter's devices do, a tow rope on or off, and its coolant hotter
    /// (bench 3).
    Unplug,
    Gates,
    Tow,
    Soak,
    /// The motor's overload relay taken away (bench 3); the cell lab's weak cell, nail, fire barriers, coolant pump and BMS reset (bench 5).
    Weaken,
    Nail,
    Barrier,
    Pump,
    Reset,
    /// The next time warp (bench 5).
    Warp,
    /// The next scene; its scale halved or doubled (bench 6).
    NextScene,
    Smaller,
    Larger,
    /// The bench started again.
    Rebuild,
}

/// The bench on the stand.
pub(crate) enum Rig {
    /// Bench 1.
    Cold(Box<ColdStart>),
    /// Bench 1's engine on its mounts.
    Mounted(Box<MountedEngine>),
    /// Bench 1's engine with its circuits and what goes wrong with them.
    Troubled(Box<TroubledEngine>),
    /// Bench 1's mower.
    Mower(Box<Mower>),
    /// Bench 1's gas turbine on its test stand.
    Turbine(Box<TestStand>),
    /// Bench 1's petrol engine on its dynamometer.
    Petrol(Box<PetrolStand>),
    /// Bench 2.
    Farm(Box<Farm>),
    /// Bench 2's site with standby power.
    Standby(Box<Standby>),
    /// Bench 2's switchyard.
    Yard(Box<Yard>),
    /// Bench 2's searchlight.
    Searchlight(Box<Searchlight>),
    /// Bench 2's express.
    Express(Box<Express>),
    /// Bench 3's motor starts.
    Motor(Box<MotorStart>),
    /// Bench 3's workshop motor.
    Workshop(Box<Workshop>),
    /// Bench 3's hoist.
    Hoist(Box<Hoist>),
    /// Bench 3's e-axle.
    Axle(Box<Axle>),
    /// Bench 4's powershift on the dyno.
    Tractor(Box<Tractor>),
    /// Bench 4's split-μ axle.
    Split(Box<SplitAxle>),
    /// Bench 4's PTO and baler.
    Pto(Box<PtoRig>),
    /// Bench 4's truck, its clutch and its box.
    Truck(Box<TruckRig>),
    /// Bench 4's articulated truck and its automated box.
    Artic(Box<Artic>),
    /// Bench 4's car, with one of three boxes.
    Car(Box<CarRig>),
    /// Bench 4's towed compressor and what it feeds.
    Air(Box<SiteAir>),
    /// Bench 4's log splitter.
    Splitter(Box<Splitter>),
    /// Bench 4's backhoe loader.
    Backhoe(Box<Backhoe>),
    /// Bench 4's four-wheel drive.
    Offroad(Box<Offroad>),
    /// Bench 4's tail lift.
    TailLift(Box<TailLift>),
    /// Bench 4's bucket elevator.
    Elevator(Box<Elevator>),
    /// Bench 4's disc mower.
    Mowing(Box<Mowing>),
    /// Bench 3's chainsaw.
    Saw(Box<Chainsaw>),
    /// Bench 3's water main.
    Main(Box<WaterMain>),
    /// Bench 4's cab on a winter night.
    Night(Box<NightCab>),
    /// Bench 4's power steering.
    Helped(Box<Helped>),
    /// Bench 4's stepless tractor box.
    Stepless(Box<SplitRig>),
    /// Bench 4's scooter.
    Scooter(Box<Scooter>),
    /// Bench 5's cell lab.
    Cells(Box<CellLab>),
    /// Bench 5's crank rig.
    Crank(Box<CrankRig>),
    /// Bench 5's tank wagons.
    Wagons(Box<Pair>),
    /// Bench 6.
    Scene(Box<MachineScene>),
    /// Nothing could be built: the panel says why.
    Broken,
}

/// The lab's state.
#[derive(Resource)]
pub(crate) struct Lab {
    /// The bench's number, 1 to 6.
    pub(crate) bench: u8,
    pub(crate) cold: ColdSettings,
    /// Bench 1's station (the cold start, the engine on its mounts), which engine that is, and its mounts, an index
    /// into `stations::HEAVES`.
    pub(crate) engine_station: usize,
    pub(crate) mounted: Build,
    /// The state of its mounts.
    pub(crate) rubbers: Mounts,
    pub(crate) mounts: usize,
    /// The trouble picked for bench 1's third station, and whether that runs faster than time.
    pub(crate) trouble: Trouble,
    pub(crate) hurried: bool,
    /// The charge in the gas turbine's battery, an index into `CELLS`.
    pub(crate) cells: usize,
    /// Which engine stands on bench 1's dynamometer.
    pub(crate) make: Make,
    pub(crate) sharing: Sharing,
    /// Bench 2's station: the pair of sets, the site with standby power, the switchyard, the searchlight, then the express.
    pub(crate) power_station: usize,
    /// Bench 2's load, tenths of a set's rating; bench 4's, tenths of the plough's.
    pub(crate) farm_load: u8,
    pub(crate) dyno_load: u8,
    /// Whether the dyno has the loader's driveline on it instead of the tractor's.
    pub(crate) loader: bool,
    /// Bench 4's PTO's limiter, an index into `Limiter::ALL`.
    pub(crate) limiter: usize,
    /// Bench 4's car's box.
    pub(crate) gearing: Gearing,
    pub(crate) scene: (MachineKind, usize),
    /// Bench 3's station (the four starts, then the e-axle) and its accelerator, tenths (−10 to 10).
    pub(crate) motor_station: usize,
    /// The motor its starts start.
    pub(crate) model: Model,
    pub(crate) demand: i8,
    /// Bench 4's station (the dyno, the split-μ axle, the PTO, the truck) and the axle's differential (of `split::STATIONS`).
    pub(crate) drive_station: usize,
    pub(crate) diff: usize,
    /// Bench 5's station (cells, crank, wagons), its time warp's index, the rig's bath cold, and the wagons'
    /// braking, quarters of a m/s².
    pub(crate) storage_station: usize,
    pub(crate) warp: usize,
    pub(crate) crank_cold: bool,
    pub(crate) braking: u8,
    pub(crate) rig: Rig,
    /// The last frames' times, ms, oldest first.
    pub(crate) frames: Vec<Split>,
    /// The drawn flywheels' angles, rad.
    pub(crate) angles: Vec<f64>,
    /// A line on what the last key did, for the panel.
    pub(crate) note: String,
    rebuild: bool,
    pub(crate) drawn: bool,
}

/// The starts a press wears bench 1's starter's brushes by.
const BRUSHES: f64 = 10_000.0;

/// How long bench 1's glow plugs burn on after it runs, s, where they do.
const AFTER_GLOW: f64 = 60.0;
/// The charges bench 1 steps round.
const CHARGES: [f64; 4] = [1.0, 0.75, 0.5, 0.3];

/// The charges the gas turbine's battery steps round: full, nearly empty, and too little to start it on.
const CELLS: [f64; 3] = [1.0, 0.05, 0.02];

/// The scene after `kind`, round from the last to the first.
pub(crate) fn after(kind: MachineKind) -> MachineKind {
    let all = MachineKind::ALL;
    let at = all.iter().position(|k| *k == kind).unwrap_or(0);
    all.get(at + 1).or(all.first()).copied().unwrap_or(kind)
}

impl Lab {
    /// The scene bench 6 opens on: the lightest.
    pub(crate) const FIRST_SCENE: MachineKind = MachineKind::Gensets;

    /// The lab on bench 1, the cold start at −18 °C.
    pub(crate) fn new() -> Self {
        let mut lab = Self {
            bench: 1,
            cold: ColdSettings::default(),
            engine_station: 0,
            power_station: 0,
            mounted: Build::FourBare,
            rubbers: Mounts::default(),
            mounts: 1,
            trouble: Trouble::Belt,
            hurried: false,
            cells: 0,
            make: Make::Eight,
            sharing: Sharing::Droop,
            farm_load: 0,
            dyno_load: 10,
            loader: false,
            limiter: 0,
            gearing: Gearing::Automatic,
            scene: (Self::FIRST_SCENE, 1),
            motor_station: 0,
            model: Model::Textbook,
            demand: 10,
            drive_station: 0,
            diff: 0,
            storage_station: 0,
            warp: 0,
            crank_cold: true,
            braking: 4,
            rig: Rig::Broken,
            frames: Vec::new(),
            angles: Vec::new(),
            note: String::new(),
            rebuild: false,
            drawn: false,
        };
        lab.build();
        lab
    }

    /// The PTO's limiter.
    pub(crate) fn limiter(&self) -> Limiter {
        Limiter::ALL.get(self.limiter).copied().unwrap_or_default()
    }

    /// Builds the bench afresh from its settings.
    pub(crate) fn build(&mut self) {
        self.rig = match self.bench {
            1 if self.engine_station == 1 => stations::build_mounted(self.mounted, self.mounts, self.rubbers),
            1 if self.engine_station == 2 => TroubledEngine::new().map(|e| Rig::Troubled(Box::new(e))),
            1 if self.engine_station == 3 => Mower::new().map(|m| Rig::Mower(Box::new(m))),
            1 if self.engine_station == 4 => {
                let charge = CELLS.get(self.cells).copied().unwrap_or(1.0);
                Some(Rig::Turbine(Box::new(TestStand::new(charge, 0))))
            }
            1 if self.engine_station == 5 => PetrolStand::new(self.make, 0).map(|s| Rig::Petrol(Box::new(s))),
            1 => ColdStart::new(self.cold).map(|c| Rig::Cold(Box::new(c))),
            2 if self.power_station == 1 => Standby::new().map(|s| Rig::Standby(Box::new(s))),
            2 if self.power_station == 2 => Some(Rig::Yard(Box::new(Yard::new(false)))),
            2 if self.power_station == 4 => Some(Rig::Express(Box::new(Express::new()))),
            2 if self.power_station == 3 => Searchlight::new().map(|s| Rig::Searchlight(Box::new(s))),
            2 => Farm::pair().map(|mut f| {
                f.set_sharing(self.sharing);
                f.set_load(f64::from(self.farm_load) / 10.0);
                Rig::Farm(Box::new(f))
            }),
            3 => stations::build_motor(self.motor_station, self.demand, self.model),
            4 => match self.drive_station {
                0 => {
                    let load = dyno_torque(self.loader, self.dyno_load);
                    let dyno = if self.loader { Tractor::loader(load) } else { Tractor::new(load) };
                    dyno.map(|t| Rig::Tractor(Box::new(t)))
                }
                n => stations::build_drive(n, self.diff, self.limiter(), self.gearing),
            },
            5 => stations::build_storage(self.storage_station, self.crank_cold, self.braking),
            _ => self.scene.0.build(self.scene.1).map(|s| Rig::Scene(Box::new(s))),
        }
        .unwrap_or(Rig::Broken);
        self.frames.clear();
        self.angles.clear();
        self.drawn = false;
    }

    /// Does what a key asks; returns whether the bench must be built again.
    pub(crate) fn act(&mut self, act: Act) -> bool {
        self.note.clear();
        match (act, &mut self.rig) {
            (Act::Bench(n @ 1..=6), _) => {
                self.bench = n;
                true
            }
            (Act::Bench(_), _) => false,
            (Act::Rebuild, _) => true,
            (Act::Colder | Act::Warmer, Rig::Cold(_)) => {
                let by = if act == Act::Colder { -6.0 } else { 6.0 };
                self.cold.celsius = (self.cold.celsius + by).clamp(-36.0, 30.0);
                true
            }
            (Act::Batteries, Rig::Cold(_)) => {
                self.cold.batteries = if self.cold.batteries == 1 { 2 } else { 1 };
                true
            }
            (Act::Charge, Rig::Cold(_)) => {
                let at = CHARGES.iter().position(|c| (*c - self.cold.charge).abs() < 1e-9).unwrap_or(0);
                self.cold.charge = CHARGES.get(at + 1).copied().unwrap_or(1.0);
                true
            }
            (Act::Charge, Rig::Turbine(_)) => {
                self.cells = (self.cells + 1) % CELLS.len();
                true
            }
            (Act::Glow, Rig::Cold(_)) => {
                // On until it runs, off, and on for a minute after it runs.
                (self.cold.glow, self.cold.after_glow) = match (self.cold.glow, self.cold.after_glow > 0.0) {
                    (true, false) => (false, 0.0),
                    (false, _) => (true, AFTER_GLOW),
                    (true, true) => (true, 0.0),
                };
                true
            }
            (Act::Strap, Rig::Cold(_)) => {
                self.cold.strap_years = if self.cold.strap_years < 4.0 { self.cold.strap_years + 1.0 } else { 0.0 };
                true
            }
            (Act::Start | Act::Weaken | Act::Nail | Act::Unplug | Act::Jam, Rig::Cold(c)) => {
                match act {
                    Act::Start => c.again(),
                    Act::Jam => c.jump(c.jumping().map_or(Help::None, |j| j.help).next()),
                    Act::Weaken => c.hold(),
                    Act::Unplug => c.fuel(!c.fuelled()),
                    _ => c.wear_brushes(BRUSHES),
                }
                false
            }
            (Act::LoadDown | Act::LoadUp, Rig::Farm(f)) => {
                self.farm_load = step_tenths(self.farm_load, act == Act::LoadUp);
                f.set_load(f64::from(self.farm_load) / 10.0);
                false
            }
            (Act::LoadDown | Act::LoadUp, Rig::Tractor(t)) => {
                self.dyno_load = step_tenths(self.dyno_load, act == Act::LoadUp).max(1);
                t.set_load(dyno_torque(self.loader, self.dyno_load));
                false
            }
            (Act::ShiftUp | Act::ShiftDown, Rig::Tractor(t)) => {
                if t.reading().shifting {
                    "the box is still shifting".clone_into(&mut self.note);
                } else {
                    t.shift(if act == Act::ShiftUp { 1 } else { -1 });
                }
                false
            }
            (Act::NextScene, Rig::Scene(_)) => {
                self.scene.0 = after(self.scene.0);
                true
            }
            (Act::Smaller, Rig::Scene(_)) if self.scene.1 > 1 => {
                self.scene.1 /= 2;
                true
            }
            (Act::Larger, Rig::Scene(_)) if self.scene.1 < LARGEST => {
                self.scene.1 *= 2;
                true
            }
            _ => self.act_station(act),
        }
    }

    /// One frame's four steps, timed, the flywheels turned.
    pub(crate) fn frame(&mut self) {
        let start = Instant::now();
        let warp = if matches!(self.rig, Rig::Troubled(_) | Rig::Mower(_)) { self.hurry() } else { self.warp() };
        let split = match &mut self.rig {
            Rig::Cold(c) => {
                for _ in 0..STEPS {
                    c.step();
                }
                None
            }
            Rig::Farm(f) => {
                for _ in 0..STEPS {
                    f.step();
                }
                None
            }
            Rig::Tractor(t) => {
                for _ in 0..STEPS {
                    t.step();
                }
                None
            }
            Rig::Scene(s) => Some(s.frame()),
            rig => {
                stations::step_station(rig, warp);
                None
            }
        };
        let total = start.elapsed().as_secs_f64() * 1e3;
        self.frames.push(split.unwrap_or(Split { machines: total, total }));
        if self.frames.len() > WINDOW {
            self.frames.remove(0);
        }
        let rpms = crate::look::speeds(self);
        self.angles.resize(rpms.len(), 0.0);
        let frame = 1.0 / 60.0;
        for (a, rpm) in self.angles.iter_mut().zip(rpms) {
            // Never taken back by a turn: what is geared to it by no whole number would jump.
            *a += rpm * core::f64::consts::PI / 30.0 * frame;
        }
    }
}

/// A tenth up or down, inside 0 to 10.
fn step_tenths(tenths: u8, up: bool) -> u8 {
    if up { tenths.saturating_add(1).min(10) } else { tenths.saturating_sub(1) }
}

/// The dyno's torque at `tenths` of the plough's, or on the loader of the bank's.
fn dyno_torque(loader: bool, tenths: u8) -> f64 {
    (if loader { BANK } else { PLOUGH }) * f64::from(tenths) / 10.0
}

/// What each key asks on `bench`.
fn asks(bench: u8) -> [(KeyCode, Act); 26] {
    let scene = bench == 6;
    [
        (KeyCode::BracketLeft, if scene { Act::Smaller } else { Act::Colder }),
        (KeyCode::BracketRight, if scene { Act::Larger } else { Act::Warmer }),
        (KeyCode::KeyB, Act::Batteries),
        (KeyCode::KeyC, Act::Charge),
        (KeyCode::KeyG, if bench == 3 { Act::Gates } else { Act::Glow }),
        (KeyCode::Minus, Act::LoadDown),
        (KeyCode::Equal, Act::LoadUp),
        (KeyCode::Enter, if bench == 2 { Act::Synchronise } else { Act::Start }),
        (KeyCode::KeyP, if bench == 3 { Act::LosePhase } else { Act::Pump }),
        (KeyCode::KeyU, Act::Unplug),
        (KeyCode::KeyJ, Act::Jam),
        (KeyCode::KeyK, if bench == 2 { Act::Fuel } else { Act::Weaken }),
        (KeyCode::KeyN, Act::Nail),
        (
            KeyCode::KeyF,
            match bench {
                1 => Act::Strap,
                2 | 4 => Act::Force,
                _ => Act::Barrier,
            },
        ),
        (KeyCode::KeyX, if bench == 2 { Act::Excite } else { Act::Reset }),
        (
            KeyCode::KeyT,
            match bench {
                1 => Act::Throttle,
                3 => Act::Tow,
                _ => Act::Warp,
            },
        ),
        (KeyCode::KeyO, Act::Open),
        (KeyCode::KeyH, if bench == 3 { Act::Soak } else { Act::Sharing }),
        (KeyCode::KeyL, Act::Soak),
        (KeyCode::KeyM, Act::Excite),
        (KeyCode::KeyZ, Act::Gates),
        (KeyCode::KeyD, Act::Fill),
        (KeyCode::ArrowUp, Act::ShiftUp),
        (KeyCode::ArrowDown, Act::ShiftDown),
        (KeyCode::Tab, if scene { Act::NextScene } else { Act::NextStation }),
        (KeyCode::KeyR, Act::Rebuild),
    ]
}

/// The keys, each as an [`Act`].
pub(crate) fn keys(keys: Res<ButtonInput<KeyCode>>, mut lab: ResMut<Lab>) {
    let digits = [KeyCode::Digit1, KeyCode::Digit2, KeyCode::Digit3, KeyCode::Digit4, KeyCode::Digit5, KeyCode::Digit6];
    let acts: Vec<Act> = (1..)
        .zip(digits)
        .map(|(n, k)| (k, Act::Bench(n)))
        .chain(asks(lab.bench))
        .filter(|(k, _)| keys.just_pressed(*k))
        .map(|(_, act)| act)
        .collect();
    for act in acts {
        if lab.act(act) {
            lab.rebuild = true;
        }
    }
}

/// Builds the bench again when asked, clearing what was drawn.
pub(crate) fn rebuild(
    mut commands: Commands,
    mut lab: ResMut<Lab>,
    drawn: Query<Entity, With<Drawn>>,
    mut works: kn_shell::Cast<crate::works::Piece>,
) {
    if !lab.rebuild {
        return;
    }
    works.clear();
    for entity in &drawn {
        commands.entity(entity).despawn();
    }
    lab.build();
    lab.rebuild = false;
}

/// Whether the bench was built since it was last drawn: its works are drawn in the picture it is built in, not in the one after.
pub(crate) fn fresh(lab: Res<Lab>) -> bool {
    !lab.drawn
}

/// One beat's four steps, once the bench is drawn.
pub(crate) fn step(mut lab: ResMut<Lab>) {
    if lab.drawn {
        lab.frame();
    }
}
