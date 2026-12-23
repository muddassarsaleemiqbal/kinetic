//! What the keys do to bench 4's truck.

use kn_stress::machines::artic::Artic;
use kn_stress::machines::car::{CarRig, Lever};
use kn_stress::machines::truck::{GEARS, NAMES, Slower, TruckRig};

use super::Act;

/// The truck's lever, by [`GEARS`]'s indices: reverse, neutral, then up through its gears.
const LEVER: [Option<usize>; 7] = [Some(5), None, Some(0), Some(1), Some(2), Some(3), Some(4)];
/// The hill's step under the truck, and what a press wears its clutch by, launches.
const HILL: f64 = 0.04;
const LAUNCHES: f64 = 10_000.0;
/// The hours of the pull it has now that a press works its gear for.
const HAUL: f64 = 20.0;
/// The speed the driver holds it to down a hill when it stands or crawls, km/h.
const HELD: f64 = 20.0;

/// The place on the truck's lever one up or down from `at`, no further than its ends.
fn next_gear(at: Option<usize>, up: bool) -> Option<usize> {
    let k = LEVER.iter().position(|g| *g == at).unwrap_or(1);
    let to = if up { (k + 1).min(LEVER.len() - 1) } else { k.saturating_sub(1) };
    LEVER.get(to).copied().flatten()
}

/// The hill's step under the articulated truck.
const GRADE: f64 = 0.02;

/// The hill's step under the car.
const RAMP: f64 = 0.05;

/// Does what a key asks of the car, and says it.
pub(super) fn act_car(act: Act, c: &mut CarRig, note: &mut String) {
    let word = match act {
        Act::LoadDown | Act::LoadUp => {
            c.accelerate(c.accelerator() + if act == Act::LoadUp { 0.2 } else { -0.2 });
            return;
        }
        Act::Colder | Act::Warmer => {
            c.slope(c.reading().hill + if act == Act::Warmer { RAMP } else { -RAMP });
            return;
        }
        Act::Start => {
            let to = if c.lever() == Lever::Park { Lever::Drive } else { Lever::Park };
            c.shift(to);
            if to == Lever::Park { "in park" } else { "in drive" }
        }
        Act::Jam if c.brake() => "the brakes are on",
        Act::Jam => "the brakes are off",
        Act::Nail => {
            c.part_belt();
            "its timing belt has parted"
        }
        Act::Reset if c.reading().timing.0 => {
            c.new_belt(false);
            "a new timing belt, on what valves it has"
        }
        Act::Reset => {
            c.new_belt(true);
            "a new cylinder head"
        }
        Act::Batteries if c.turn_key() => "the key is on",
        Act::Batteries => "the key is off: J on and off a few times uses up the brakes' vacuum",
        Act::Open if c.cool() => "the air conditioning is on, the cab's own air going round",
        Act::Open => "the air conditioning is off",
        Act::Glow if c.hole() => "a stone has holed its condenser",
        Act::Glow => "a new condenser and a fresh charge",
        Act::Unplug if c.puddle() => {
            "through a deep puddle: two plugs' leads are wet, and a HOT BRAKE DISC HAS CRACKED and warped"
        }
        Act::Unplug => "through a deep puddle: two of its plugs' leads are wet",
        Act::Sharing if c.keep() => "the driver keeps it to this speed on the brake pedal alone: put it on a hill",
        Act::Sharing => "the driver is off the brake pedal",
        Act::Fill if c.change_fluid() => "its brake fluid has been in it three years",
        Act::Fill => "new brake fluid",
        Act::Gates => {
            *note = format!("five more salted winters on its brake pipe: {:.2} mm of wall left", 1e3 * c.rust_pipe());
            return;
        }
        Act::Charge if c.tear_boot() => {
            "its front left caliper's boot has torn, and two salted winters have rusted its piston"
        }
        Act::Charge => "its front left caliper is overhauled",
        Act::Force => {
            *note = format!(
                "an old head of soft iron, 6 000 km more on petrol without lead: its valves' seats are {:.2} mm back",
                1e3 * c.soften_seats()
            );
            return;
        }
        Act::Weaken if c.wear_plugs() => "its plugs are 60 000 km past their change",
        Act::Weaken => "new plugs",
        Act::Pump => c.spoil_valve(),
        Act::Soak if c.perish() => "a hose behind its throttle has perished",
        Act::Soak => "a new hose",
        _ => return,
    };
    word.clone_into(note);
}

/// Does what a key asks of the articulated truck, and says it.
pub(super) fn act_artic(act: Act, a: &mut Artic, note: &mut String) {
    let word = match act {
        Act::LoadDown | Act::LoadUp => {
            a.accelerate(a.accelerator() + if act == Act::LoadUp { 0.2 } else { -0.2 });
            return;
        }
        Act::Colder | Act::Warmer => {
            a.slope(a.reading().hill + if act == Act::Warmer { GRADE } else { -GRADE });
            return;
        }
        Act::Jam if a.brake() => "the brakes are on",
        Act::Jam => "the brakes are off",
        Act::Open if a.bleed() => "the box has its air again",
        Act::Open => "the box's air line leaks: its splitter and range will not move",
        Act::Nail if a.freeze() => "weeks on a spent dryer and a night at −15 °C: the box's valves are ice",
        Act::Nail => "thawed out",
        Act::Batteries if a.wear_brake() => "a new clutch brake",
        Act::Batteries => "the clutch brake is worn out",
        _ => return,
    };
    word.clone_into(note);
}

/// Tears the truck's crankshaft seal or fits a new one, and says it.
fn crank_oil(t: &mut TruckRig) -> &'static str {
    if t.oil() {
        "its crankshaft's rear seal is torn: its oil gets on the clutch when that opens"
    } else {
        "a new crankshaft seal, and the clutch washed"
    }
}

/// Does what a key asks of the truck, and says it.
pub(super) fn act_truck(act: Act, t: &mut TruckRig, note: &mut String) {
    let name = |g: Option<usize>| g.and_then(|g| NAMES.get(g)).copied().unwrap_or("neutral");
    match act {
        Act::ShiftUp | Act::ShiftDown => {
            let to = next_gear(t.asked(), act == Act::ShiftUp);
            t.change(to);
            *note = format!("into {}", name(to));
        }
        Act::Force => {
            let to = next_gear(t.asked(), false).filter(|&g| GEARS.get(g).is_some_and(|i| *i > 0.0));
            if let Some(g) = to {
                t.ram(g);
                *note = format!("{} rammed in past its ring", name(to));
            } else {
                "nothing below to ram it into".clone_into(note);
            }
        }
        Act::LoadDown | Act::LoadUp => {
            t.accelerate(t.accelerator() + if act == Act::LoadUp { 0.2 } else { -0.2 });
        }
        Act::Colder | Act::Warmer => {
            t.slope(t.reading().hill + if act == Act::Warmer { HILL } else { -HILL });
        }
        Act::Start => t.start(),
        Act::Jam => t.brake(!t.reading().braked),
        Act::Excite => {
            let loose = t.loosen_mirror();
            let word = if loose { "its mirror's clamps are loose" } else { "its mirror's clamps done up" };
            word.clone_into(note);
        }
        Act::Weaken => t.ride(),
        Act::Open => crank_oil(t).clone_into(note),
        Act::Nail => {
            t.wear(LAUNCHES);
            "ten thousand launches on".clone_into(note);
        }
        Act::Fill => {
            t.haul(HAUL);
            "twenty hours more of this pull on this gear".clone_into(note);
        }
        Act::Batteries => {
            let held = t.unhang();
            let word = if held {
                "the prop shaft's centre bearing is back"
            } else {
                "the prop shaft's centre bearing is torn out"
            };
            word.clone_into(note);
        }
        Act::Glow => {
            let word = if t.stiffen() { "a clutch of twice the clamp on an air servo" } else { "its own clutch again" };
            word.clone_into(note);
        }
        Act::Charge => {
            let word = if t.bleed() { "its air is back" } else { "its air is bled away" };
            word.clone_into(note);
        }
        Act::Sharing => {
            let r = t.reading();
            let to = if r.held.is_some() { None } else { Some(r.road.max(HELD)) };
            t.hold_to(to);
            *note = to.map_or_else(|| "off the brakes".to_owned(), |v| format!("held to {v:.0} km/h"));
        }
        Act::Pump => {
            match t.retard() {
                Some(Slower::Eddies) => "the eddy-current retarder is on",
                Some(Slower::Oil) => "the oil retarder is on, its heat in the engine's water",
                Some(Slower::Flap) => "the engine's exhaust is shut by its flap as it holds back",
                Some(Slower::Valves) => "the engine's valves let each charge out as it is squeezed",
                None => "the pads are alone",
            }
            .clone_into(note);
        }
        Act::Soak => {
            let word = if t.freeze() {
                "a night at -25 °C, its engine kept warm: its gearbox's and its axle's oil are stiff"
            } else {
                "warm from the road, its oils at 60 °C"
            };
            word.clone_into(note);
        }
        Act::Warp => {
            next_oil(t).clone_into(note);
        }
        Act::Gates => {
            let word = if t.flatten() { "its batteries are nearly flat" } else { "its batteries are charged" };
            word.clone_into(note);
        }
        Act::Unplug => {
            t.service_brakes();
            "new brake pads and fluid".clone_into(note);
        }
        Act::Reset => {
            t.mend();
            "a new clutch disc, new gears and a new prop shaft".clone_into(note);
        }
        _ => {}
    }
}

/// The next state of its gearbox's oil: its seal torn, then out, then a new seal and full.
fn next_oil(t: &mut TruckRig) -> &'static str {
    let full = t.reading().oils.2 > 0.5;
    if full && t.sealed() {
        t.tear_seal();
        return "the lip of its gearbox's output seal is torn: it loses its oil on the road, sooner hot";
    }
    t.drain();
    if full {
        return "its gearbox's oil is let out";
    }
    if !t.sealed() {
        t.tear_seal();
    }
    "its gearbox has a new seal and its oil again"
}
