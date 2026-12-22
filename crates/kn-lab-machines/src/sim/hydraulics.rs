//! Bench 4's log splitter and its backhoe loader: their keys.

use kn_stress::machines::backhoe::{Backhoe, Function};
use kn_stress::machines::splitter::{Splitter, Wooden};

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
        Act::Reset => {
            s.service();
            "new oil, a new filter and a new pump"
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

/// Does `act` to the backhoe loader and says what it did.
pub(super) fn act_backhoe(act: Act, b: &mut Backhoe, note: &mut String) {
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
        Act::Pump => {
            let on = b.lever(Function::Breaker) > 0.0;
            b.tip(Function::Breaker, if on { 0.0 } else { 1.0 });
            if on { "the breaker stops" } else { "the breaker goes into the slab" }
        }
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
