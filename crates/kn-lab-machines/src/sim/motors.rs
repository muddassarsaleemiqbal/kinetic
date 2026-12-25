//! What the keys ask of bench 3's motor starts, its workshop's motor, its water main and its chainsaw.

use kn_stress::machines::axle::Gates;
use kn_stress::machines::chainsaw::Chainsaw;
use kn_stress::machines::starter::MotorStart;
use kn_stress::machines::water::WaterMain;
use kn_stress::machines::workshop::Workshop;

use super::Act;

/// Does what a key asks of the motor-start bench.
pub(super) fn act_motor(act: Act, m: &mut MotorStart, note: &mut String) {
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

/// Does what a key asks of the workshop motor.
pub(super) fn act_workshop(act: Act, w: &mut Workshop) {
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
pub(super) fn act_main(act: Act, main: &mut WaterMain) {
    match act {
        Act::Start => main.slam(),
        Act::Jam => main.ease(),
        Act::Weaken => main.air_vessel(),
        Act::Unplug => main.again(),
        _ => {}
    }
}

/// Does what a key asks of the chainsaw.
pub(super) fn act_saw(act: Act, saw: &mut Chainsaw) {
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
