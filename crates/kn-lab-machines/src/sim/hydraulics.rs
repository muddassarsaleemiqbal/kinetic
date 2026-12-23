//! Bench 4's log splitter, its backhoe loader and its tail lift: their keys.

use kn_couple_machines::Grade;
use kn_stress::machines::backhoe::{Backhoe, Function};
use kn_stress::machines::splitter::{Splitter, Wooden};
use kn_stress::machines::tail_lift::TailLift;
use kn_units::{Kilograms, Seconds};

use super::Act;

/// Does `act` to the splitter and says what it did.
pub(super) fn act_splitter(act: Act, s: &mut Splitter, note: &mut String) {
    let logs = |s: &Splitter, by: usize| {
        let at = Wooden::ALL.iter().position(|w| *w == s.wooden()).unwrap_or(0);
        Wooden::ALL.get((at + by) % Wooden::ALL.len()).copied().unwrap_or_default()
    };
    let word = match act {
        Act::Start => {
            s.switch();
            if s.on() { "the motor is on" } else { "the motor is off" }
        }
        Act::LoadUp | Act::LoadDown => {
            let way = if act == Act::LoadUp { 1.0 } else { -1.0 };
            s.push_lever(if s.lever() * way > 0.0 { 0.0 } else { way });
            match (s.lever() > 0.0, s.lever() < 0.0) {
                (true, _) => "the ram goes out",
                (_, true) => "the ram goes back",
                _ => "the lever is let go",
            }
        }
        Act::ShiftUp | Act::ShiftDown => {
            let next = logs(s, if act == Act::ShiftUp { 1 } else { Wooden::ALL.len() - 1 });
            if s.lay(next) { next.name() } else { "the ram is in the way: back with it first" }
        }
        Act::Jam => {
            if s.stick() {
                "the unloading valve is stuck: both gears push on"
            } else {
                "the unloading valve is free"
            }
        }
        Act::Nail => {
            s.spill();
            "a pinch of dust falls into the tank"
        }
        Act::Unplug => {
            if s.rag() {
                "a rag lies over the strainer: the pump draws bubbles"
            } else {
                "the strainer is clear"
            }
        }
        Act::Weaken => {
            let tight = s.reading().flange.0 < 2.0;
            if tight {
                s.tighten();
                "its pressure flange's bolts are tight again"
            } else {
                s.shake();
                "a week's shaking: its pressure flange's bolts are slacker"
            }
        }
        Act::Soak => {
            if s.reading().burst {
                s.rehose();
                "a new hose"
            } else {
                s.season();
                "a year of sun and rubbing for its hose"
            }
        }
        Act::Sharing => {
            if s.swap_valve() {
                "a small solenoid valve in place of its lever"
            } else {
                "its own lever valve"
            }
        }
        Act::Reset => {
            s.service();
            if s.grade() == Grade::Vg22 {
                "winter oil (VG 22), a new filter and a new pump"
            } else {
                "new oil (VG 46), a new filter and a new pump"
            }
        }
        Act::Colder | Act::Warmer => {
            s.leave(if act == Act::Warmer { s.site().warmer() } else { s.site().colder() });
            s.site().name()
        }
        _ => return,
    };
    word.clone_into(note);
}

/// A lever pushed `way`: to its end, on into its detent if it is there and has one, or let go if it stands the other way.
fn pushed(lever: f64, way: f64, detent: f64) -> f64 {
    let along = lever * way;
    if along < 0.0 {
        0.0
    } else if along < 1.0 || detent * way < 0.0 {
        way
    } else {
        detent
    }
}

/// The breaker's lever: on or off, or with its hose apart and under pressure, back, which lets the hose down.
fn work_breaker(b: &mut Backhoe) -> &'static str {
    let (coupled, push) = b.reading().coupling;
    let (to, word) = match b.lever(Function::Breaker).abs() > 0.0 {
        true => (0.0, "the breaker's lever is let go"),
        false if coupled => (1.0, "the breaker goes into the slab"),
        false if push > 500.0 => (-1.0, "the breaker's lever goes back: its hose lets down"),
        false => (1.0, "the breaker's lever goes on, and its hose fills"),
    };
    b.tip(Function::Breaker, to);
    word
}

/// Its electrics on their keys: the key to the starter, and a walk through a flat battery and an open diode.
fn wires_fault(act: Act, b: &mut Backhoe) -> Option<&'static str> {
    let r = b.reading();
    match act {
        Act::Fill => {
            let r = b.reading();
            if r.fill.0 > 0.0 || r.fill.1 {
                b.fuel_up(false);
                Some("the nozzle is back on the pump")
            } else {
                b.fuel_up(true);
                Some("filling it from the pump's nozzle")
            }
        }
        Act::Excite => {
            let turning = r.electric.1 > 1.0;
            b.crank(!turning);
            Some(if turning { "the key let go" } else { "the key turned to the starter" })
        }
        Act::Gates => {
            if r.electric.2 > 0.5 && r.electric.3 < 50.0 {
                b.battery(0.08);
                Some("its battery is down to a twelfth of its charge")
            } else if r.electric.3 < 50.0 {
                b.battery(1.0);
                b.diode(true);
                Some("a charged battery, but one of the alternator's diodes is open")
            } else {
                b.diode(false);
                Some("a new rectifier in the alternator")
            }
        }
        _ => None,
    }
}

/// Its fuel and cooling faults on their keys: the filter clogs in three steps and is renewed, the lift pump dies and
/// is renewed, the tank is drained or filled, a cold morning comes and goes, and the cooling goes wrong a step at a
/// time: the fan belt, the thermostat, the core. `None` for any other key.
fn fuel_fault(act: Act, b: &mut Backhoe) -> Option<&'static str> {
    let r = b.reading();
    match act {
        Act::Force => {
            let to = match r.fuel_faults.0 {
                c if c < 0.5 => 0.9,
                c if c < 0.92 => 0.95,
                c if c < 0.96 => 0.97,
                _ => 0.0,
            };
            b.clog(to);
            Some(match to {
                t if t > 0.96 => "its fuel filter is all but shut",
                t if t > 0.9 => "its fuel filter is nineteen twentieths clogged",
                t if t > 0.0 => "its fuel filter is nine tenths clogged",
                _ => "a new fuel filter",
            })
        }
        Act::Open => {
            b.lift_pump(!r.fuel_faults.1);
            Some(if r.fuel_faults.1 { "its lift pump has died" } else { "a new lift pump" })
        }
        Act::Batteries => Some(match (r.fuel.0 < 1.0, r.fuel_tank.2, r.fuel_tank.1 > 0.0) {
            (false, false, false) => {
                b.refuel(0.0);
                "the tank drained dry"
            }
            (true, ..) => {
                b.refuel(130.0);
                b.cap(true);
                "the tank filled, 130 L, but dirt has blocked its cap"
            }
            (_, true, _) => {
                b.cap(false);
                b.water(2.0);
                "its cap is clear again, and two litres of water are under the fuel"
            }
            _ => {
                b.drain_water(10.0);
                b.refuel(130.0);
                "the water drained off the tank, and it is full again"
            }
        }),
        Act::Glow => {
            let (belt, stuck, covered) = r.water_faults;
            match (belt, stuck.is_some(), covered > 0.0) {
                (true, false, false) => {
                    b.fan_belt(false);
                    Some("its fan belt has gone")
                }
                (false, ..) => {
                    b.fan_belt(true);
                    b.thermostat(Some(0.0));
                    Some("a new belt, but its thermostat is stuck shut")
                }
                (_, true, _) => {
                    b.thermostat(None);
                    b.cover(0.95);
                    Some("a free thermostat, and its radiator packed with chaff")
                }
                _ => {
                    b.cover(0.0);
                    Some("the radiator cleaned out")
                }
            }
        }
        Act::Soak => {
            if r.oil.2 > 0.0 {
                b.oil_filter(0.0);
                b.oil_line(0.0);
                Some("a new oil filter, and its oil line mended")
            } else if r.oil.1 > 13.0 {
                b.oil_filter(0.98);
                Some("its oil filter is all but shut")
            } else {
                b.oil_line(2e-5);
                Some("its oil line is cut at the gallery")
            }
        }
        Act::Charge => {
            b.morning(!r.fuel_faults.2);
            Some(if r.fuel_faults.2 {
                "an ordinary day, 20 °C"
            } else {
                "a cold morning, −12 °C, with summer diesel in it"
            })
        }
        _ => None,
    }
}

/// Does `act` to the backhoe loader and says what it did.
pub(super) fn act_backhoe(act: Act, b: &mut Backhoe, note: &mut String) {
    if let Some(word) = wires_fault(act, b) {
        word.clone_into(note);
        return;
    }
    if let Some(word) = fuel_fault(act, b) {
        word.clone_into(note);
        return;
    }
    let push = |b: &mut Backhoe, f: Function, way: f64, detent: f64| {
        let to = pushed(b.lever(f), way, detent);
        b.tip(f, to);
        to
    };
    let word = match act {
        Act::LoadUp | Act::LoadDown => {
            let to = push(b, Function::Lift, if act == Act::LoadUp { 1.0 } else { -1.0 }, -2.0);
            match to {
                t if t > 0.0 => "the lift goes up",
                t if t < -1.0 => "the lift floats",
                t if t < 0.0 => "the lift goes down",
                _ => "the lift is let go",
            }
        }
        Act::ShiftUp | Act::ShiftDown => {
            let to = push(b, Function::Bucket, if act == Act::ShiftUp { 1.0 } else { -1.0 }, 2.0);
            match to {
                t if t > 1.0 => "the bucket dumps on its rod end's oil too",
                t if t > 0.0 => "the bucket dumps",
                t if t < 0.0 => "the bucket curls",
                _ => "the bucket is let go",
            }
        }
        Act::Jam => {
            let to = push(b, Function::Leg, if b.lever(Function::Leg).abs() > 0.0 { 0.0 } else { 1.0 }, 1.0);
            b.tip(Function::Leg, to);
            if to > 0.0 { "the stabiliser goes down" } else { "the stabiliser is let go on its check" }
        }
        Act::Colder | Act::Warmer => {
            let way = if act == Act::Warmer { 1.0 } else { -1.0 };
            b.steer(if b.wheel() * way > 0.0 { 0.0 } else { way });
            if b.wheel().abs() > 0.0 { "the wheel is turned hard" } else { "the wheel is let go" }
        }
        Act::Pump => work_breaker(b),
        Act::Reset => match (b.reading().coupling.0, b.couple()) {
            (true, _) => "the breaker's coupling is pulled apart",
            (_, true) => "the breaker's hose is coupled on again",
            _ => "the coupling WILL NOT GO TOGETHER: its hose is under pressure",
        },
        Act::Start => {
            b.throttle(true);
            "the hand throttle a step up"
        }
        Act::Sharing => {
            b.throttle(false);
            "the hand throttle a step down"
        }
        Act::Nail => {
            if b.burst() {
                "the lift's hose HAS BURST"
            } else {
                "a new hose, and the tank filled"
            }
        }
        Act::Unplug => {
            b.drain(10.0);
            "ten litres out of the tank"
        }
        Act::Weaken => match b.reading().bucket.0 {
            kg if kg < 1.0 => {
                b.fill(600.0);
                "600 kg in the bucket: lift it on a full lever to weigh it"
            }
            kg if kg < 700.0 => {
                b.fill(1_200.0);
                "1,200 kg in the bucket"
            }
            kg if kg < 1_300.0 => {
                b.fill(2_000.0);
                "2,000 kg in the bucket"
            }
            _ => {
                b.fill(0.0);
                "the bucket tipped out"
            }
        },
        _ => return,
    };
    word.clone_into(note);
}

/// What the tail lift is given to lift, kg.
const LOADS: [f64; 4] = [0.0, 500.0, 850.0, 1_000.0];
/// A battery nearly flat, and how much dust falls in its tank, kg.
const FLAT: f64 = 0.02;
const DUST: f64 = 2e-4;
/// A night, s.
const NIGHT: f64 = 12.0 * 3_600.0;

/// The tail lift on the road, with what its keys start with.
pub(super) fn tail_lift() -> Option<TailLift> {
    TailLift::new(850.0, 1.0)
}

/// Does `act` to the tail lift and says what it did.
pub(super) fn act_tail_lift(act: Act, t: &mut TailLift, note: &mut String) {
    let word = match act {
        Act::LoadUp | Act::LoadDown => {
            let way = if act == Act::LoadUp { 1.0 } else { -1.0 };
            t.press(if t.button() * way < 0.0 { 0.0 } else { way });
            match t.button() {
                b if b > 0.0 => "its up button is held",
                b if b < 0.0 => "its down button is held",
                _ => "its button is let go",
            }
        }
        Act::ShiftUp | Act::ShiftDown => {
            let at = LOADS.iter().position(|l| *l >= t.load()).unwrap_or(0);
            let to = if act == Act::ShiftUp { at + 1 } else { at + LOADS.len() - 1 };
            let load = LOADS.get(to % LOADS.len()).copied().unwrap_or(0.0);
            if let Some(new) = TailLift::new(load, t.reading().charge) {
                *t = new;
            }
            "another load, down on the road"
        }
        Act::Pump => {
            if t.pump() {
                "someone works the hand pump"
            } else {
                "the hand pump is let be"
            }
        }
        Act::Unplug => {
            if t.swap_cable() {
                "an old thin cable to its battery"
            } else {
                "its right cable again"
            }
        }
        Act::Nail => {
            t.spill(Kilograms::new(DUST));
            "a pinch of dust falls into its tank"
        }
        Act::Sharing => {
            t.leave(Seconds::new(NIGHT));
            "a night goes by"
        }
        Act::Start => {
            let charge = if t.reading().charge > FLAT { FLAT } else { 1.0 };
            if let Some(new) = TailLift::new(t.load(), charge) {
                *t = new;
            }
            if charge < 1.0 { "a truck whose battery is FLAT" } else { "a truck with a full battery" }
        }
        _ => return,
    };
    word.clone_into(note);
}

#[cfg(test)]
mod tests {
    use super::pushed;

    #[test]
    fn a_lever_goes_to_its_end_then_its_detent_then_back() {
        // The lift: up is 1 with no detent, down is -1 and then its float.
        assert_eq!([pushed(0.0, 1.0, -2.0), pushed(1.0, 1.0, -2.0)], [1.0, 1.0]);
        assert_eq!([pushed(1.0, -1.0, -2.0), pushed(0.0, -1.0, -2.0)], [0.0, -1.0]);
        assert_eq!([pushed(-1.0, -1.0, -2.0), pushed(-2.0, 1.0, -2.0)], [-2.0, 0.0]);
    }
}
