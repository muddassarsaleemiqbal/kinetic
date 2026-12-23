//! The digger's levers in a person's hands: the arrows are its left lever (the house round, the stick out and in), `I`,
//! `K`, `J` and `L` its right one (the boom up and down, the bucket curled and opened), `Y` and `H` its tracks ahead and
//! back and `B` and `N` its turning on them; `Z`, held, is the pedal of a breaker
//! or closes a grapple, which `Shift` with it opens; and `O` goes to the bench's next digger. The first of them pressed takes the levers from its operator, whose digging
//! cycle waits until `G` gives them back. A key held puts its lever over as far as it goes; the valve behind it opens as
//! fast as a hand moves it (`kn_stress::machines::digger`), and the oil does the rest.
//!
//! The dozer's are the same two hands: `Y` and `H` its tracks ahead and back, `B` and `N` its turning, `I` and `K` its blade up and
//! down, and `G` gives them back. `L` has its blade follow the laser on its tripod, whoever drives, and `O` kicks the tripod or sets it up again.
//! The wheel loader's are too: `Y` and `H` its throttle ahead and back, `B` and `N` its steering wheel, `I`
//! and `K` its arms up and down and `J` and `L` its bucket rolled back and tipped; `Z` puts its parking brake on or off and `O` turns its
//! engine's key off or on.

use bevy::prelude::*;
use kn_stress::machines::{digger, loader};
use kn_stress::terrain::benches::{Cabs, Hold};
use kn_stress::traction::bench::haul::{Leg, Panel, Parts};
use kn_stress::traction::dozer::{self, Beam};

use crate::sim::Lab;

/// Each lever's two keys: over to plus one, and to minus one.
const ARM: [[KeyCode; 2]; 4] = [
    [KeyCode::ArrowLeft, KeyCode::ArrowRight],
    [KeyCode::KeyI, KeyCode::KeyK],
    [KeyCode::ArrowUp, KeyCode::ArrowDown],
    [KeyCode::KeyL, KeyCode::KeyJ],
];
const TRACKS: [[KeyCode; 2]; 2] = [[KeyCode::KeyY, KeyCode::KeyH], [KeyCode::KeyB, KeyCode::KeyN]];
/// The pedal that works a breaker, where the digger has one.
const PEDAL: KeyCode = KeyCode::KeyZ;
const BLADE: [KeyCode; 2] = [KeyCode::KeyI, KeyCode::KeyK];
/// The keys, for the panel.
const HELP: &str = "arrows slew, stick  I K boom  J L bucket  Y H drive  B N turn  U a frosty weekend (Shift: a hot one)  Enter a season, sand in its centre joint, its pins ungreased (Shift: 12,000 turns on its slewing ring)";
const BLADE_HELP: &str =
    "Y H drive  B N turn  I K blade up, down  L blade on the laser  O kick its tripod or set it up";
const BUCKET: [KeyCode; 2] = [KeyCode::KeyJ, KeyCode::KeyL];
const LOADER_HELP: &str =
    "Y H drive  B N steer  I K arms up, down  J L bucket back, tipped  Z parking brake  O engine off, on";

/// Where the held keys put a lever.
fn over(keys: &ButtonInput<KeyCode>, [plus, minus]: [KeyCode; 2]) -> f64 {
    f64::from(i8::from(keys.pressed(plus)) - i8::from(keys.pressed(minus)))
}

/// Puts the levers of the bench's dozer, or of the digger in hand, the bench's first until `O` goes to the next, where the keys have them.
/// `Enter` works a digger a season with sand on its centre joint and no grease in its pins, and with Shift works its slewing ring 12,000 turns; `U` leaves a digger out over a frosty weekend, and with Shift over a hot one.
pub(crate) fn pull(keys: Res<ButtonInput<KeyCode>>, mut lab: ResMut<Lab>) {
    let shift = keys.any_pressed([KeyCode::ShiftLeft, KeyCode::ShiftRight]);
    match &mut *lab {
        Lab { hold: Some(Hold::Cabs(Cabs::Diggers(cabs))), cab, .. } => {
            let count = cabs.frames().len().max(1);
            *cab %= count;
            if keys.just_pressed(KeyCode::KeyO) {
                cabs.take(*cab, None);
                *cab = (*cab + 1) % count;
            }
            if keys.just_pressed(KeyCode::Enter) {
                if shift {
                    cabs.wear_ring(*cab, 12_000.0);
                } else {
                    cabs.season(*cab);
                }
            }
            if keys.just_pressed(KeyCode::KeyU) {
                cabs.leave(*cab, if shift { digger::Left::Summer } else { digger::Left::Frost });
            }
            if let Some(held) = grip(&keys, cabs.taken(*cab), ARM.into_iter().chain(TRACKS).chain([[PEDAL; 2]])) {
                let hands = || digger::Hands {
                    arm: ARM.map(|k| over(&keys, k)),
                    tracks: TRACKS.map(|k| over(&keys, k)),
                    pedal: f64::from(i8::from(keys.pressed(PEDAL))) * if shift { -1.0 } else { 1.0 },
                };
                cabs.take(*cab, held.then(hands));
            }
        }
        Lab { hold: Some(Hold::Cabs(Cabs::Dozers(cabs))), .. } => {
            if keys.just_pressed(KeyCode::KeyL) {
                cabs.guide(0);
            }
            if keys.just_pressed(KeyCode::KeyO) {
                cabs.kick(0);
            }
            if let Some(held) = grip(&keys, cabs.taken(0), TRACKS.into_iter().chain([BLADE])) {
                let [drive, turn] = TRACKS.map(|k| over(&keys, k));
                let hands = dozer::Hands { drive, turn, blade: over(&keys, BLADE) };
                cabs.take(0, held.then_some(hands));
            }
        }
        Lab { hold: Some(Hold::Cabs(Cabs::Loaders(cabs))), .. } => {
            if let Some(held) =
                grip(&keys, cabs.taken(0), TRACKS.into_iter().chain([BLADE, BUCKET, [PEDAL, KeyCode::KeyO]]))
            {
                let [drive, turn] = TRACKS.map(|k| over(&keys, k));
                let before = cabs.grip(0).unwrap_or_default();
                let hands = loader::Grip {
                    drive,
                    turn,
                    arms: over(&keys, BLADE),
                    bucket: over(&keys, BUCKET),
                    parks: before.parks != keys.just_pressed(PEDAL),
                    off: before.off != keys.just_pressed(KeyCode::KeyO),
                };
                cabs.take(0, held.then_some(hands));
            }
        }
        _ => {}
    }
}

/// Whether a person has levers that these `pairs` of keys work, `taken` before: the first of them pressed takes them and `G` gives them back.
/// None where nothing changes.
fn grip(keys: &ButtonInput<KeyCode>, taken: bool, pairs: impl Iterator<Item = [KeyCode; 2]>) -> Option<bool> {
    if taken && keys.just_pressed(KeyCode::KeyG) {
        return Some(false);
    }
    (taken || keys.any_pressed(pairs.flatten())).then_some(true)
}

/// The panel's lines: whose hands the levers are in, and the instruments of the bench's dozer or of the digger in hand, `cab`.
pub(crate) fn lines(cabs: &Cabs, cab: usize) -> Vec<String> {
    let (taken, help, gauges) = match cabs {
        Cabs::Diggers(c) => {
            let readings = c.readings();
            let own = readings.get(cab % readings.len().max(1));
            let breaker = own.and_then(|r| r.breaker).map(|(rate, energy, blows)| {
                format!("breaker {:.0} blows a minute of {:.1} kJ, {blows} so far\n", 60.0 * rate, 1e-3 * energy)
            });
            let more = if readings.len() > 1 { "  Z breaker or grapple (Shift opens)  O next digger" } else { "" };
            (c.taken(cab), format!("{HELP}{more}"), own.map(gauges).into_iter().chain(breaker).collect::<Vec<_>>())
        }
        Cabs::Dozers(c) => (
            c.taken(0),
            BLADE_HELP.to_owned(),
            c.readings()
                .first()
                .map(|r| [Some(dials(r)), r.guide.map(|g| graded(&g.0))])
                .into_iter()
                .flatten()
                .flatten()
                .collect(),
        ),
        Cabs::Loaders(c) => {
            let truck = c.truck().map(|(parts, panel, leg)| aboard(&parts, &panel, leg));
            (c.taken(0), LOADER_HELP.to_owned(), c.readings().first().map(board).into_iter().chain(truck).collect())
        }
    };
    let whose = if taken { "in your hands (G gives them back)" } else { "in its operator's (any key takes them)" };
    let mut out = vec![format!("levers {whose}: {help}\n")];
    out.extend(gauges);
    out
}

/// A dozer's instruments: its engine, its tracks' oil, and what its blade pushes and where its edge is.
fn dials(r: &dozer::Reading) -> String {
    let power = r.power.unwrap_or_default();
    let [left, right] = power.bar;
    format!(
        "engine {:.0} rpm {:.0} N m; tracks {left:.0} and {right:.0} bar; blade pushes {:.0} kN, its edge {:+.2} m over the tracks; \
         sunk {:.0} mm\n",
        power.engine.0 * 30.0 / core::f64::consts::PI,
        power.engine.1,
        r.push / 1e3,
        r.blade,
        r.sinkage * 1e3
    )
}

/// What the dozer's laser and its receiver show.
fn graded(g: &dozer::Guided) -> String {
    let beam = match g.beam {
        Beam::Levelling => "is levelling itself",
        Beam::Sweeping => "sweeps its plane",
        Beam::Leaning => "leans too far to level itself",
        Beam::Knocked => "HAS BEEN KNOCKED and is shut: O sets it up again",
    };
    let blade = match (g.on, g.low) {
        (false, _) => "the blade is by hand".to_owned(),
        (true, None) => "its receiver HAS LOST the beam, the blade stays where it was".to_owned(),
        (true, Some(low)) => format!("the blade follows it, {:+.0} mm off the grade", -1e3 * low),
    };
    format!("laser {beam}; {blade}\n")
}

/// What gets by the seals of a digger's centre joint, where any does: on the ground past the top one, and between its lines.
fn joint(passes: &[f64]) -> String {
    let ground = passes.first().map_or(0.0, |q| q.abs());
    let within: f64 = passes.iter().skip(1).map(|q| q.abs()).sum();
    if ground + within == 0.0 {
        return String::new();
    }
    format!("; its centre joint weeps {ground:.1} L/min on the ground and passes {within:.1} between its lines")
}

/// A loader's instruments: its engine, its pump and what the steering takes of it first, its load, what stands on its axles, and its brakes.
fn board(r: &loader::Reading) -> String {
    let [a, b, c, d] = r.tyres.map(|t| t / 1e3);
    let brakes = r.brakes;
    let held = if brakes.parks > 100.0 { "the parking brake on" } else { "the parking brake off" };
    let weighed = r.weighed.map_or_else(String::new, |kg| format!(" ({:.1} t by its scale)", kg / 1e3));
    let low = if brakes.warns { "; LOW BRAKE PRESSURE" } else { "" };
    format!(
        "engine {:.0} rpm, {:+.1} km/h; pump {:.0} bar {:.0} L/min, the steering {:.0} L/min of it; folded {:+.0} deg; {:.1} t in the bucket{weighed}, its pin \
         {:.1} m up; rear axle {:.0} kN, front {:.0} kN\nbrakes: {:.0} and {:.0} bar stored{}, {:.0} bar on the discs, {held}{low}\n",
        r.rpm,
        r.speed * 3.6,
        r.bar,
        r.flow,
        r.steers,
        r.fold.to_degrees(),
        r.load / 1e3,
        r.height,
        a + b,
        c + d,
        brakes.stored[0],
        brakes.stored[1],
        if brakes.charging { ", charging" } else { "" },
        brakes.pressed[0]
    )
}

/// The truck that a loader fills: what its driver is at, its engine, its body and how deep the load lies in it.
fn aboard(p: &Parts, r: &Panel, leg: Leg) -> String {
    let does = match leg {
        Leg::Comes => "comes",
        Leg::Loads => "stands to be loaded",
        Leg::Hauls => "hauls",
        Leg::Tips => "tips",
        Leg::Clears => "pulls out from its heap",
        Leg::Done => "has done",
    };
    let deep = p.bed.and_then(|b| b.load).map_or(0.0, |[_, size]| size.y);
    let weighed = r.weighed.map_or_else(String::new, |t| format!(", {t:.1} t when it last went up"));
    format!(
        "the truck {does}: engine {:.0} rpm, its load {deep:.2} m deep, its body {:.0} deg up on {:.0} bar{weighed}\n",
        r.rpm, r.body.0, r.body.1
    )
}

/// How loose a digger's pins are, where any knocks.
fn pins(plays: &[f64]) -> String {
    let [stick, bucket, rocker, link] = plays else { return String::new() };
    if plays.iter().all(|p| *p <= 0.0) {
        return String::new();
    }
    let mm = |p: &f64| p * 1e3;
    format!(
        "; its pins knock: {:.1} mm loose at the stick, {:.1} at the bucket, {:.1} and {:.1} at its rocker",
        mm(stick),
        mm(bucket),
        mm(rocker),
        mm(link)
    )
}

/// A digger's instruments: its engine and its pump, what its rams push and what stands on its bucket.
fn gauges(r: &digger::Reading) -> String {
    let push = |k: usize| r.rams.get(k).copied().unwrap_or(0.0) / 1e3;
    format!(
        "engine {:.0} rpm, pump {:.0} bar {:.0} L/min, its oil at {:.0} °C; boom {:.0}, stick {:.0}, bucket {:.0} kN; ground under the bucket {:.0} \
         kN; leaning {:.1} deg{}{}\n",
        r.rpm,
        r.bar,
        r.flow,
        r.oil.0,
        push(0) + push(1),
        push(2),
        push(3),
        r.floor / 1e3,
        r.tilt.to_degrees(),
        joint(&r.passes),
        pins(&r.plays)
    )
}
