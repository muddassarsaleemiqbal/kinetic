//! The benches that are rows of stations: bench 1's engine on its mounts and with its troubles beside its cold start; bench 3's motor started four ways and the e-axle; bench 4's powershift
//! dyno (built in `sim`), split-μ axle, PTO and truck; bench 5's cell lab, crank rig and tank wagons. What their keys do and
//! how a frame steps them.

use kn_stress::machines::air::SiteAir;
use kn_stress::machines::artic::Artic;
use kn_stress::machines::axle::{Axle, Gates};
use kn_stress::machines::backhoe::Backhoe;
use kn_stress::machines::car::{CarRig, Gearing};
use kn_stress::machines::cells::{self, CellLab, Duty};
use kn_stress::machines::chainsaw::Chainsaw;
use kn_stress::machines::crank::{CHARGERS, CrankRig, Lid, Load, RATES};
use kn_stress::machines::elevator::Elevator;
use kn_stress::machines::farm::Sharing;
use kn_stress::machines::hoist::Hoist;
use kn_stress::machines::hydro::split::SplitRig;
use kn_stress::machines::mounted::{Build, MountedEngine, Mounts};
use kn_stress::machines::mower::Mower;
use kn_stress::machines::mowing::Mowing;
use kn_stress::machines::night::NightCab;
use kn_stress::machines::offroad::{Case, Ground, Offroad};
use kn_stress::machines::petrol::Make;
use kn_stress::machines::pto::{Limiter, PtoRig};
use kn_stress::machines::scooter::Scooter;
use kn_stress::machines::split::{self, SplitAxle};
use kn_stress::machines::splitter::Splitter;
use kn_stress::machines::starter::{Method, Model, MotorStart};
use kn_stress::machines::tractor::{CREEP, Tractor};
use kn_stress::machines::trouble::Trouble;
use kn_stress::machines::truck::TruckRig;
use kn_stress::machines::wagon::Pair;
use kn_stress::machines::water::WaterMain;
use kn_stress::machines::workshop::Workshop;

use kn_units::Seconds;

use super::air::act_air;
use super::elevator::act_elevator;
use super::express::act_express;
use super::helped::act_helped;
use super::hoist::act_hoist;
use super::hydraulics::{act_backhoe, act_splitter, act_tail_lift, tail_lift};
use super::mowing::act_mowing;
use super::night::act_night;
use super::offroad::act_offroad;
use super::petrol::act_petrol;
use super::scooter::act_scooter;
use super::searchlight::act_searchlight;
use super::standby::act_standby;
use super::stepless::act_stepless;
use super::truck::{act_artic, act_car, act_truck};
use super::turbine::act_turbine;
use super::yard::act_yard;
use super::{Act, Lab, Rig, STEPS};

/// Bench 1's stations: the cold start, the engine on its mounts, the engine with its circuits and their troubles, the mower, the gas turbine, a petrol
/// engine on a dynamometer.
pub(crate) const ENGINE_STATIONS: usize = 6;
/// How many times faster than time the last two of them can run: its troubles take minutes.
pub(crate) const HURRY: u32 = 8;
/// The mounts it can stand on, by the frequency they heave it at, Hz: soft hydraulic mounts, a vehicle's rubber, a
/// tractor's stiff blocks, and next to bolted down.
pub(crate) const HEAVES: [f64; 4] = [6.0, 9.0, 18.0, 36.0];
/// The dynamometer's step on it, N·m.
pub(crate) const HELD: f64 = 100.0;
/// The troubled engine's brake's step, N·m.
const BRAKE: f64 = 50.0;
/// The grass's step before the mower, a share of the thickest.
const GRASS: f64 = 0.25;
/// How old its mounts can be, years.
const OLD: f64 = 12.0;
/// The mounted engine's most, N·m.
const HELD_MOST: f64 = 400.0;
/// What the hoist is given to lift, kg: its rating.
const HOISTED: f64 = 2_500.0;
/// Bench 3's stations: the four starts, the workshop's single-phase motor, the e-axle, the hoist, the chainsaw,
/// then the water main.
pub(crate) const MOTOR_STATIONS: usize = Method::ALL.len() + 5;
/// Bench 2's stations: the pair of sets, the site with standby power.
const POWER_STATIONS: usize = 5;
/// Bench 4's stations: the powershift dyno, the split-μ axle, the PTO, the truck.
pub(crate) const DRIVE_STATIONS: usize = 17;
/// Bench 5's stations: the cell lab, the crank rig, the wagons.
pub(crate) const STORAGE_STATIONS: usize = 3;
/// The time warps of the cell lab and the crank rig: real time, a minute a second, ten minutes a second.
pub(crate) const WARPS: [f64; 3] = [1.0, 60.0, 600.0];
/// The rig's two baths, °C.
const BATHS: (f64, f64) = (25.0, -18.0);
/// The e-axle's coolant round, °C: as it starts, a hard-driven car's, and two its magnets do not take.
const COOLANT: f64 = 20.0;
const SOAKS: [f64; 3] = [90.0, 125.0, 155.0];
/// The e-axle's accelerator steps, tenths, and the wagons' braking steps, quarters of a m/s².
const DEMAND_STEP: i8 = 2;
const BRAKING_MOST: u8 = 8;

/// Bench 1's engine on its mounts, at rest.
pub(crate) fn build_mounted(build: Build, mounts: usize, state: Mounts) -> Option<Rig> {
    MountedEngine::on(build, HEAVES.get(mounts).copied()?, state).map(|m| Rig::Mounted(Box::new(m)))
}

/// Bench 3's station `k`, its starts with the motor `model`.
pub(crate) fn build_motor(station: usize, demand: i8, model: Model) -> Option<Rig> {
    match Method::ALL.get(station) {
        Some(m) => MotorStart::new(*m, model).map(|m| Rig::Motor(Box::new(m))),
        None if station == Method::ALL.len() => Some(Rig::Workshop(Box::new(Workshop::new()))),
        None if station == Method::ALL.len() + 2 => Hoist::new(HOISTED).map(|h| Rig::Hoist(Box::new(h))),
        None if station == Method::ALL.len() + 3 => Chainsaw::new().map(|c| Rig::Saw(Box::new(c))),
        None if station > Method::ALL.len() + 3 => WaterMain::new().map(|m| Rig::Main(Box::new(m))),
        None => Axle::new().map(|mut a| {
            a.set_demand(f64::from(demand) / 10.0);
            Rig::Axle(Box::new(a))
        }),
    }
}

/// Bench 4's station `k` past the dyno: the split-μ axle with differential `diff`, the PTO, the truck, the articulated one, the car on `gearing`, the
/// towed compressor, the log splitter, the backhoe loader, the four-wheel drive, the tail lift, the bucket elevator, the scooter, the disc mower, the cab at night, the power steering or the stepless box.
pub(crate) fn build_drive(station: usize, diff: usize, limiter: Limiter, gearing: Gearing) -> Option<Rig> {
    match station {
        1 => SplitAxle::station(diff).map(|a| Rig::Split(Box::new(a))),
        2 => PtoRig::with(limiter).map(|p| Rig::Pto(Box::new(p))),
        3 => TruckRig::new().map(|t| Rig::Truck(Box::new(t))),
        4 => Artic::new().map(|a| Rig::Artic(Box::new(a))),
        6 => SiteAir::new().map(|a| Rig::Air(Box::new(a))),
        7 => Splitter::new().map(|s| Rig::Splitter(Box::new(s))),
        8 => Backhoe::new().map(|b| Rig::Backhoe(Box::new(b))),
        9 => Offroad::new(Case::PartTime, Ground::Snow, 0.18).map(|o| Rig::Offroad(Box::new(o))),
        16 => SplitRig::ranged(200.0).map(|s| Rig::Stepless(Box::new(s))),
        15 => Some(Rig::Helped(Box::default())),
        14 => NightCab::new().map(|c| Rig::Night(Box::new(c))),
        13 => Mowing::new(false).map(|m| Rig::Mowing(Box::new(m))),
        12 => Scooter::new().map(|s| Rig::Scooter(Box::new(s))),
        11 => Elevator::new().map(|e| Rig::Elevator(Box::new(e))),
        10 => tail_lift().map(|t| Rig::TailLift(Box::new(t))),
        _ => CarRig::new(gearing).map(|c| Rig::Car(Box::new(c))),
    }
}

/// Bench 5's station `k`.
pub(crate) fn build_storage(station: usize, cold: bool, braking: u8) -> Option<Rig> {
    match station {
        0 => CellLab::new().map(|c| Rig::Cells(Box::new(c))),
        1 => CrankRig::new(if cold { BATHS.1 } else { BATHS.0 }).map(|r| Rig::Crank(Box::new(r))),
        _ => Some(Rig::Wagons(Box::new(Pair::new(0.25 * f64::from(braking))))),
    }
}

/// The next of the rates the crank rig draws at, up or down from what it does now: down from the least is rest.
fn next_rate(load: Load, up: bool) -> Load {
    let at = match load {
        Load::Draw(a) => RATES.iter().position(|r| (r - a).abs() < 1e-9),
        Load::Rest | Load::Crank | Load::Charge(_) => None,
    };
    let to = match (at, up) {
        (None, true) => Some(0),
        (None, false) | (Some(0), false) => None,
        (Some(k), true) => Some((k + 1).min(RATES.len() - 1)),
        (Some(k), false) => Some(k - 1),
    };
    to.and_then(|k| RATES.get(k)).map_or(Load::Rest, |a| Load::Draw(*a))
}

/// Does what a key asks of the motor-start bench.
fn act_motor(act: Act, m: &mut MotorStart, note: &mut String) {
    let word = match act {
        Act::Start => {
            if m.started() {
                m.stop();
            } else {
                m.start();
            }
            return;
        }
        Act::Jam => {
            m.jam();
            return;
        }
        Act::Soak => match m.compensate() {
            Some(true) => "the drive makes up the motor's slip",
            Some(false) => "the drive leaves the motor its slip",
            None => "only a drive can make up a motor's slip",
        },
        Act::Open => match m.clog() {
            Some(true) => "its heat sink and its contacts are full of dust",
            Some(false) => "it is blown out",
            None => "only the soft starter and the drive have a heat sink",
        },
        Act::Weaken => {
            m.block_relay();
            "its overload protection is gone"
        }
        Act::Unplug => match m.earth() {
            Some(true) => "its supply's star point is earthed, as nearly every works' is",
            Some(false) => "its supply's star point hangs free, as a ship's or a theatre's does",
            None => "a drive's output has no star point to earth",
        },
        Act::Fill => match m.chafe() {
            Some(1) => "one phase of its cable touches its frame",
            Some(2) => "a second phase touches its frame",
            Some(_) => "a new cable",
            None => "only without a drive",
        },
        Act::LosePhase if !m.lose_phase() => "the drive's rectifier runs on two phases: nothing to show",
        _ => return,
    };
    word.clone_into(note);
}

impl Lab {
    /// Does what a key asks on benches 1, 3, 4 and 5; returns whether the bench must be built again.
    pub(crate) fn act_station(&mut self, act: Act) -> bool {
        match (act, &mut self.rig) {
            (
                Act::NextStation,
                Rig::Motor(_) | Rig::Workshop(_) | Rig::Axle(_) | Rig::Hoist(_) | Rig::Saw(_) | Rig::Main(_),
            ) => {
                self.motor_station = (self.motor_station + 1) % MOTOR_STATIONS;
                true
            }
            (Act::Nail, Rig::Motor(_)) => {
                self.model = if self.model == Model::Textbook { Model::Catalogue } else { Model::Textbook };
                true
            }
            (_, Rig::Motor(m)) => {
                act_motor(act, m, &mut self.note);
                false
            }
            (Act::LoadDown | Act::LoadUp, Rig::Axle(a)) => {
                let by = if act == Act::LoadUp { DEMAND_STEP } else { -DEMAND_STEP };
                self.demand = (self.demand + by).clamp(-10, 10);
                a.set_demand(f64::from(self.demand) / 10.0);
                false
            }
            (Act::Unplug, Rig::Axle(a)) => {
                a.unplug();
                false
            }
            (Act::Start | Act::Weaken | Act::Jam | Act::Reset | Act::Nail | Act::Open, Rig::Axle(a)) => {
                match act {
                    Act::Start => a.connect(),
                    Act::Nail => a.crush(),
                    Act::Weaken => a.spoil_precharge(),
                    Act::Jam => a.wet(),
                    Act::Open => a.misfuse(),
                    _ => a.mend(),
                }
                false
            }
            (Act::Gates, Rig::Axle(a)) => {
                a.set_gates(match a.reading().gates {
                    Gates::Driven => Gates::Off,
                    Gates::Off => Gates::Shorted,
                    Gates::Shorted => Gates::Driven,
                });
                false
            }
            (Act::LosePhase, Rig::Axle(a)) => {
                let word =
                    if a.stop_pump() { "the inverter's coolant pump has stopped" } else { "its pump turns again" };
                word.clone_into(&mut self.note);
                false
            }
            (Act::Tow, Rig::Axle(a)) => {
                a.tow(a.reading().tow.is_none());
                false
            }
            (Act::Soak, Rig::Axle(a)) => {
                let was = a.coolant();
                a.soak(SOAKS.iter().copied().find(|t| *t > was + 1.0).unwrap_or(COOLANT));
                false
            }
            (_, Rig::Hoist(h)) => {
                act_hoist(act, h, &mut self.note);
                false
            }
            (_, Rig::Saw(s)) => {
                act_saw(act, s);
                false
            }
            (_, Rig::Main(m)) => {
                act_main(act, m);
                false
            }
            (_, Rig::Workshop(w)) => {
                act_workshop(act, w);
                false
            }
            _ => self.act_storage(act),
        }
    }

    /// Does what a key asks on bench 5's stations; returns whether the bench must be built again.
    fn act_storage(&mut self, act: Act) -> bool {
        match (act, &mut self.rig) {
            (Act::NextStation, Rig::Cells(_) | Rig::Crank(_) | Rig::Wagons(_)) => {
                self.storage_station = (self.storage_station + 1) % STORAGE_STATIONS;
                true
            }
            (Act::Start, Rig::Cells(c)) => {
                c.set_duty(match c.duty() {
                    Duty::Rest => Duty::Discharge,
                    Duty::Discharge => Duty::Charge,
                    Duty::Charge => Duty::Fast,
                    Duty::Fast => Duty::Rest,
                });
                false
            }
            (Act::Weaken, Rig::Cells(c)) => {
                c.weaken();
                false
            }
            (Act::Nail, Rig::Cells(c)) => {
                c.nail();
                false
            }
            (Act::Barrier, Rig::Cells(c)) => {
                let on = !c.setup().barrier;
                c.set_barrier(on);
                false
            }
            (Act::Pump, Rig::Cells(c)) => {
                let on = !c.setup().pump;
                c.set_pump(on);
                false
            }
            (Act::Reset, Rig::Cells(c)) => {
                c.reset();
                false
            }
            (Act::Warp, Rig::Cells(_) | Rig::Crank(_)) => {
                self.warp = (self.warp + 1) % WARPS.len();
                false
            }
            (Act::Start, Rig::Crank(r)) => {
                r.set_load(Load::Crank);
                false
            }
            (Act::Charge, Rig::Crank(r)) => {
                let [right, stuck] = CHARGERS;
                r.set_load(match r.load() {
                    Load::Charge(v) if v > right => Load::Rest,
                    Load::Charge(_) => Load::Charge(stuck),
                    _ => Load::Charge(right),
                });
                false
            }
            (Act::Nail, Rig::Crank(r)) => {
                r.month();
                "a month on".clone_into(&mut self.note);
                false
            }
            (Act::Barrier, Rig::Crank(r)) => {
                r.cover(match r.housing().lid() {
                    Lid::Off => Lid::Vented,
                    Lid::Vented => Lid::Shut,
                    Lid::Shut => Lid::Off,
                });
                false
            }
            (Act::Jam, Rig::Crank(r)) => {
                let lit = r.spark();
                if lit { "the gas went off" } else { "a spark, and nothing lit" }.clone_into(&mut self.note);
                false
            }
            (Act::Pump, Rig::Crank(r)) => {
                r.top_up();
                false
            }
            (Act::LoadDown | Act::LoadUp, Rig::Crank(r)) => {
                let load = next_rate(r.load(), act == Act::LoadUp);
                r.set_load(load);
                false
            }
            (Act::Colder | Act::Warmer, Rig::Crank(r)) => {
                let cold = act == Act::Colder;
                self.crank_cold = cold;
                r.bathe(if cold { BATHS.1 } else { BATHS.0 });
                false
            }
            (Act::LoadDown | Act::LoadUp, Rig::Wagons(_)) => {
                let was = self.braking;
                self.braking = if act == Act::LoadUp {
                    (self.braking + 1).min(BRAKING_MOST)
                } else {
                    self.braking.saturating_sub(1).max(1)
                };
                was != self.braking
            }
            _ => self.act_drive(act),
        }
    }

    /// Does what a key asks on bench 1's stations; returns whether the bench must be built again.
    fn act_engine(&mut self, act: Act) -> bool {
        match (act, &mut self.rig) {
            (
                Act::NextStation,
                Rig::Cold(_) | Rig::Mounted(_) | Rig::Troubled(_) | Rig::Mower(_) | Rig::Turbine(_) | Rig::Petrol(_),
            ) => {
                self.engine_station = (self.engine_station + 1) % ENGINE_STATIONS;
                true
            }
            (_, Rig::Turbine(s)) => {
                act_turbine(act, s, &mut self.note);
                false
            }
            (Act::Unplug, Rig::Petrol(_)) => {
                self.make = if self.make == Make::Eight { Make::Nine } else { Make::Eight };
                true
            }
            (_, Rig::Petrol(s)) => {
                act_petrol(act, s, &mut self.note);
                false
            }
            (Act::Start, Rig::Mounted(m)) => {
                m.key();
                false
            }
            (act, Rig::Mower(m)) if act != Act::Throttle => {
                act_mower(act, m, &mut self.note);
                false
            }
            (Act::Start, Rig::Troubled(e)) => {
                e.turn_key();
                false
            }
            (Act::Barrier, Rig::Troubled(e)) => {
                e.shut();
                false
            }
            (Act::Jam, Rig::Troubled(e)) => {
                e.make(self.trouble);
                false
            }
            (Act::Throttle, Rig::Troubled(_) | Rig::Mower(_)) => {
                self.hurried = !self.hurried;
                false
            }
            (Act::LoadDown | Act::LoadUp, Rig::Troubled(e)) => {
                let by = if act == Act::LoadUp { BRAKE } else { -BRAKE };
                e.set_load(e.load() + by);
                false
            }
            (Act::ShiftUp | Act::ShiftDown, Rig::Troubled(_)) => {
                let n = Trouble::ALL.len();
                let at = Trouble::ALL.iter().position(|t| *t == self.trouble).unwrap_or(0);
                let to = if act == Act::ShiftUp { at + 1 } else { at + n - 1 } % n;
                self.trouble = Trouble::ALL.get(to).copied().unwrap_or(Trouble::None);
                false
            }
            (Act::Throttle, Rig::Mounted(m)) => {
                let open = !m.open();
                m.throttle(open);
                false
            }
            (Act::LoadDown | Act::LoadUp, Rig::Mounted(m)) => {
                let by = if act == Act::LoadUp { HELD } else { -HELD };
                let to = (m.load() + by).clamp(0.0, HELD_MOST);
                m.set_load(to);
                false
            }
            (Act::Colder | Act::Warmer, Rig::Mounted(_)) => {
                let was = self.mounts;
                self.mounts = if act == Act::Warmer { (was + 1).min(HEAVES.len() - 1) } else { was.saturating_sub(1) };
                was != self.mounts
            }
            (Act::Nail, Rig::Mounted(_)) => {
                self.rubbers.years = if self.rubbers.years > 0.0 { 0.0 } else { OLD };
                true
            }
            (Act::Weaken, Rig::Mounted(_)) => {
                self.rubbers.torn = !self.rubbers.torn;
                true
            }
            (Act::ShiftUp | Act::ShiftDown, Rig::Mounted(_)) => {
                let n = Build::ALL.len();
                let at = Build::ALL.iter().position(|b| *b == self.mounted).unwrap_or(0);
                let to = if act == Act::ShiftUp { at + 1 } else { at + n - 1 } % n;
                self.mounted = Build::ALL.get(to).copied().unwrap_or(Build::FourBare);
                true
            }
            _ => self.act_farm(act),
        }
    }

    /// Does what a key asks of bench 2's second set, or of its site; returns whether the bench must be built again.
    fn act_farm(&mut self, act: Act) -> bool {
        if act == Act::NextStation
            && matches!(self.rig, Rig::Farm(_) | Rig::Standby(_) | Rig::Yard(_) | Rig::Searchlight(_) | Rig::Express(_))
        {
            self.power_station = (self.power_station + 1) % POWER_STATIONS;
            return true;
        }
        if let Rig::Standby(s) = &mut self.rig {
            act_standby(act, s, &mut self.note);
            return false;
        }
        if let Rig::Express(e) = &mut self.rig {
            act_express(act, e, &mut self.note);
            return false;
        }
        if let Rig::Searchlight(s) = &mut self.rig {
            act_searchlight(act, s, &mut self.note);
            return false;
        }
        if let Rig::Yard(y) = &mut self.rig {
            act_yard(act, y, &mut self.note);
            return false;
        }
        let Rig::Farm(f) = &mut self.rig else { return false };
        match act {
            Act::Synchronise => {
                f.synchronise(1);
                if f.synchronising().is_none() {
                    "the second set is already on the bus".clone_into(&mut self.note);
                }
            }
            Act::Force => f.force(1),
            Act::Fuel => {
                if let Some(s) = f.sets_mut().get_mut(1) {
                    let on = !s.reading().fuelled;
                    s.fuel(on);
                    let word = if on { "the second set has its fuel" } else { "the second set's fuel is cut" };
                    word.clone_into(&mut self.note);
                }
            }
            Act::Excite => {
                if let Some(s) = f.sets_mut().get_mut(1) {
                    let on = !s.excited();
                    s.excite(on);
                    let word =
                        if on { "the second set's exciter is mended" } else { "the second set's exciter has failed" };
                    word.clone_into(&mut self.note);
                }
            }
            Act::Nail => {
                if let Some(s) = f.sets_mut().get_mut(1) {
                    let whole = !s.sensed();
                    s.sense(whole);
                    let word = if whole {
                        "the second set's regulator senses its volts again"
                    } else {
                        "the second set's voltage-sensing lead is broken"
                    };
                    word.clone_into(&mut self.note);
                }
            }
            Act::Pump | Act::Jam => {
                if let Some(s) = f.sets_mut().first_mut() {
                    let word = match (act, if act == Act::Pump { s.stifle() } else { s.starve_bearing() }) {
                        (Act::Pump, true) => "a tarpaulin has been sucked onto the first set's louvres",
                        (Act::Pump, false) => "the first set breathes again",
                        (_, true) => "the first set's bearing has lost its grease",
                        (_, false) => "the first set's bearing is greased",
                    };
                    word.clone_into(&mut self.note);
                }
            }
            Act::Unplug => {
                let cut = f.line_cut().is_none();
                f.cut_line(cut.then_some(1));
                let word = match (self.sharing, cut) {
                    (Sharing::Droop, _) => "no matter on droop: H for the load-share line",
                    (Sharing::Line, true) => "the load-share line to the second set is cut",
                    (Sharing::Line, false) => "the load-share line is joined again",
                };
                word.clone_into(&mut self.note);
            }
            Act::Open => f.open(1),
            Act::Sharing => {
                self.sharing = if self.sharing == Sharing::Droop { Sharing::Line } else { Sharing::Droop };
                f.set_sharing(self.sharing);
            }
            _ => {}
        }
        false
    }

    /// Does what a key asks on bench 4's stations; returns whether the bench must be built again.
    fn act_drive(&mut self, act: Act) -> bool {
        if act == Act::NextStation && self.bench == 4 {
            self.drive_station = (self.drive_station + 1) % DRIVE_STATIONS;
            return true;
        }
        match (act, &mut self.rig) {
            (Act::Start, Rig::Tractor(_)) => {
                self.loader = !self.loader;
                // A carry on the loader, the plough on the tractor.
                self.dyno_load = if self.loader { 2 } else { 10 };
                true
            }
            (Act::Weaken | Act::Nail | Act::Fill | Act::Pump, Rig::Tractor(t)) => {
                act_tractor(act, t, &mut self.note);
                false
            }
            (Act::ShiftUp | Act::ShiftDown, Rig::Split(_)) => {
                let n = split::STATIONS.len();
                self.diff = if act == Act::ShiftUp { (self.diff + 1) % n } else { (self.diff + n - 1) % n };
                true
            }
            (Act::Start, Rig::Pto(p)) => {
                p.toggle();
                false
            }
            (Act::ShiftUp | Act::ShiftDown, Rig::Pto(_)) => {
                let n = Limiter::ALL.len();
                let by = if act == Act::ShiftUp { 1 } else { n - 1 };
                self.limiter = (self.limiter + by) % n;
                self.note = format!("the baler's drive on {}", self.limiter().name());
                true
            }
            (Act::Nail, Rig::Pto(p)) => {
                let word = if p.winter() {
                    "a winter out of doors: the slip clutch has rusted together"
                } else {
                    "only a slip clutch rusts together: Up or Down for one"
                };
                word.clone_into(&mut self.note);
                false
            }
            (Act::Jam, Rig::Pto(p)) => {
                p.jam();
                false
            }
            (Act::ShiftUp | Act::ShiftDown, Rig::Car(_)) => {
                let k = Gearing::ALL.iter().position(|g| *g == self.gearing).unwrap_or(0);
                let to = if act == Act::ShiftUp { k + 1 } else { k + Gearing::ALL.len() - 1 };
                self.gearing = Gearing::ALL.get(to % Gearing::ALL.len()).copied().unwrap_or(Gearing::Automatic);
                self.gearing.name().clone_into(&mut self.note);
                true
            }
            (_, rig) => {
                if act_power(act, rig, &mut self.note) {
                    return false;
                }
                self.act_engine(act)
            }
        }
    }

    /// How many times faster than time the troubled engine and the mower run.
    pub(crate) fn hurry(&self) -> f64 {
        if self.hurried { f64::from(HURRY) } else { 1.0 }
    }

    /// The time warp, a multiple of real time.
    pub(crate) fn warp(&self) -> f64 {
        WARPS.get(self.warp).copied().unwrap_or(1.0)
    }
}

/// Does `act` to the powershift on its dyno: its lock-up, its cooler and its left final drive.
fn act_tractor(act: Act, t: &mut Tractor, note: &mut String) {
    let word = match act {
        Act::Weaken => match t.switch_lock() {
            Some(true) => "the converter may lock up",
            Some(false) => "the converter's lock-up clutch is switched off",
            None if t.creeps() => {
                t.creep(None);
                "the inching pedal is let up: its pack takes it away"
            }
            None => {
                t.creep(Some(CREEP));
                "the inching pedal holds it to 0.2 km/h, its engine fast"
            }
        },
        Act::Nail if t.tear_seal() => "a stone tears its left final drive's seal",
        Act::Nail => "a new seal, and topped up",
        Act::Fill if t.unplug() => "its left final drive's drain plug is lost",
        Act::Fill => "a new plug and new oil",
        Act::Pump => match t.block_cooler() {
            Some(true) => "the oil cooler is blocked with chaff",
            Some(false) => "the oil cooler is blown clear",
            None => "it has no oil cooler here",
        },
        _ => return,
    };
    word.clone_into(note);
}

/// Does `act` to bench 4's air and oil, its compressor, its splitter, its backhoe loader, its tail lift, its elevator, its scooter, its disc mower, its cab at night, its steering or its stepless box, or to its cars and trucks; `false` for a rig that is none of these.
fn act_power(act: Act, rig: &mut Rig, note: &mut String) -> bool {
    match rig {
        Rig::Air(s) => act_air(act, s, note),
        Rig::Splitter(s) => act_splitter(act, s, note),
        Rig::Backhoe(b) => act_backhoe(act, b, note),
        Rig::Offroad(o) => act_offroad(act, o, note),
        Rig::TailLift(t) => act_tail_lift(act, t, note),
        Rig::Elevator(e) => act_elevator(act, e, note),
        Rig::Scooter(s) => act_scooter(act, s, note),
        Rig::Mowing(m) => act_mowing(act, m, note),
        Rig::Night(c) => act_night(act, c, note),
        Rig::Helped(h) => act_helped(act, h, note),
        Rig::Stepless(s) => act_stepless(act, s, note),
        Rig::Car(c) => act_car(act, c, note),
        Rig::Artic(a) => act_artic(act, a, note),
        Rig::Truck(t) => act_truck(act, t, note),
        _ => return false,
    }
    true
}

/// One frame's four steps of a station; `false` if the rig is not one.
pub(crate) fn step_station(rig: &mut Rig, warp: f64) -> bool {
    let dt = cells::DT * warp;
    for _ in 0..STEPS {
        match rig {
            Rig::Mounted(m) => m.step(),
            Rig::Troubled(e) => {
                for _ in 0..if warp > 1.0 { HURRY } else { 1 } {
                    let _ = e.step();
                }
            }
            Rig::Mower(m) => {
                for _ in 0..if warp > 1.0 { HURRY } else { 1 } {
                    m.step();
                }
            }
            Rig::Turbine(s) => s.step(),
            Rig::Petrol(s) => s.step(),
            Rig::Motor(m) => m.step(),
            Rig::Axle(a) => a.step(),
            Rig::Workshop(w) => w.step(),
            Rig::Saw(s) => s.step(),
            // Its reaches set its own step, far shorter than a frame's, so it takes as many as the frame holds.
            Rig::Main(m) => {
                let mut left = 1.0 / 60.0;
                for _ in 0..64u8 {
                    m.step();
                    left -= m.dt();
                    if left <= 0.0 {
                        break;
                    }
                }
            }
            Rig::Hoist(h) => h.step(),
            Rig::Cells(c) => c.step(dt),
            Rig::Crank(r) => r.step(dt),
            Rig::Wagons(p) => p.step(),
            Rig::Split(a) => a.step(),
            Rig::Pto(p) => p.step(),
            Rig::Truck(t) => t.step(),
            Rig::Artic(a) => a.step(),
            Rig::Car(c) => c.step(),
            Rig::Air(s) => s.step(),
            Rig::Splitter(s) => s.step(),
            Rig::Standby(s) => s.step(),
            Rig::Yard(y) => y.step(),
            Rig::Searchlight(s) => s.step(),
            Rig::Express(e) => e.step(),
            Rig::Backhoe(b) => b.step(),
            Rig::Offroad(o) => o.step(),
            Rig::TailLift(t) => t.step(),
            Rig::Elevator(e) => e.step(),
            Rig::Scooter(s) => s.step(),
            Rig::Mowing(m) => m.step(),
            Rig::Helped(h) => h.step(),
            Rig::Stepless(s) => s.step(),
            // Twenty times as fast as time.
            Rig::Night(c) => c.step(Seconds::new(20.0 * cells::DT)),
            _ => return false,
        }
    }
    true
}

/// Does what a key asks of the workshop motor.
fn act_workshop(act: Act, w: &mut Workshop) {
    match act {
        Act::Start => w.key(),
        Act::Jam => w.jam(),
        Act::LosePhase => w.dry(),
        Act::Weaken => w.spoil_switch(),
        Act::Charge => w.fit_run(),
        Act::Unplug => w.protect(),
        Act::Colder | Act::Warmer => w.push(act == Act::Warmer),
        Act::Fill => w.plug(),
        Act::Reset => w.reset_drum(),
        Act::LoadDown | Act::LoadUp => w.draw(act == Act::LoadUp),
        Act::Nail => w.stick(),
        Act::Gates => w.coke(),
        _ => {}
    }
}

/// Does what a key asks of the water main.
fn act_main(act: Act, main: &mut WaterMain) {
    match act {
        Act::Start => main.slam(),
        Act::Jam => main.ease(),
        Act::Weaken => main.air_vessel(),
        Act::Unplug => main.again(),
        _ => {}
    }
}

/// Does what a key asks of the chainsaw.
fn act_saw(act: Act, saw: &mut Chainsaw) {
    match act {
        Act::Start => saw.throttle(if saw.reading().throttle > 0.5 { 0.0 } else { 1.0 }),
        Act::Jam => saw.cut(0.25, 150.0),
        Act::LosePhase => saw.pinch(),
        Act::Weaken => saw.kickback(),
        Act::Unplug => saw.brake(!saw.reading().braked),
        Act::Nail => saw.age_seal(),
        Act::Reset => saw.mend(),
        _ => {}
    }
}

/// Does `act` to the mower and says what there is to say of it.
fn act_mower(act: Act, m: &mut Mower, note: &mut String) {
    let word = match act {
        Act::Start => return m.pull(),
        Act::Jam => return m.screen(),
        Act::Strap => return m.shroud(),
        Act::LoadDown | Act::LoadUp => return m.meet(m.grass() + if act == Act::LoadUp { GRASS } else { -GRASS }),
        Act::Nail if m.gum() => "its governor's linkage is gummed up",
        Act::Nail => "its governor's linkage is clean",
        Act::Unplug => {
            m.soak();
            "hosed down, lead and all: it dries as it stands warm"
        }
        Act::Weaken if m.swap_plug() => "a sooted plug, three hundred hours old",
        Act::Weaken => "a new plug",
        _ => return,
    };
    word.clone_into(note);
}

#[cfg(test)]
mod tests {
    use kn_stress::machines::crank::{Load, RATES};

    use super::next_rate;

    #[test]
    fn the_rig_steps_up_and_down_its_rates() {
        let (low, top) = (RATES[0], RATES[RATES.len() - 1]);
        assert_eq!(next_rate(Load::Rest, true), Load::Draw(low));
        assert_eq!(next_rate(Load::Crank, true), Load::Draw(low));
        assert_eq!(next_rate(Load::Draw(low), false), Load::Rest);
        assert_eq!(next_rate(Load::Draw(top), true), Load::Draw(top));
        assert_eq!(next_rate(Load::Draw(RATES[1]), true), Load::Draw(RATES[2]));
    }
}
