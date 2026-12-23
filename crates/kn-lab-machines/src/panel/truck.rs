//! The panel's lines for bench 4's truck.

use kn_couple_machines::ClutchState;
use kn_drivetrain::gearbox::Solenoid;
use kn_drivetrain::gearbox::Synchro;
use kn_drivetrain::shaft::Whirling;
use kn_stress::machines::artic::{Artic, Phase, place};
use kn_stress::machines::car::{BrakeReading, CarRig, ClimateReading, Gearing, Lever, Misfires, ValveReading};
use kn_stress::machines::truck::{NAMES, Slower, TruckReading, TruckRig};

use crate::palette::Tone;

/// Bench 4's truck: its clutch and its box.
pub(super) fn truck_lines(t: &TruckRig) -> Vec<(String, Tone)> {
    let r = t.reading();
    let name = |g: usize| NAMES.get(g).copied().unwrap_or("?");
    let gear = match r.gear {
        Synchro::Neutral => "neutral".to_owned(),
        Synchro::Syncing(g) => format!("going into {}", name(g)),
        Synchro::Engaged(g) if r.broken => format!("in {}, its teeth gone", name(g)),
        Synchro::Engaged(g) if r.pitted > 1e-3 => {
            format!("in {}, whining, {:.1} % of its teeth's faces pitted", name(g), 100.0 * r.pitted)
        }
        Synchro::Engaged(g) => format!("in {}", name(g)),
    };
    let (state, tone) = match r.state {
        ClutchState::Sound => ("sound", Tone::Good),
        ClutchState::Fading => ("smoking, its friction falling", Tone::Bad),
        ClutchState::Glazed => ("glazed", Tone::Busy),
        ClutchState::Spent => ("worn to its rivets", Tone::Bad),
    };
    let oil = match r.crank_seal {
        (_, lost, wet) if wet > 0.0 => format!(", OIL on it from the crank's seal, {lost:.2} L lost"),
        (true, lost, _) => format!(", the crank's seal beside it torn, {lost:.2} L lost"),
        _ => String::new(),
    };
    let clash = if r.clash > 0.0 { format!("; last clash {:.0} N·m at its input", r.clash) } else { String::new() };
    let prop = match r.prop {
        Whirling::Straight => "straight".to_owned(),
        Whirling::Shaking => format!("SHAKING, bowed {:.1} mm", 1e3 * r.bow),
        Whirling::Bent => format!("BENT, bowed {:.0} mm", 1e3 * r.bow),
        Whirling::Gone => "TORN OFF, no drive".to_owned(),
    };
    vec![
        (
            format!(
                "bench 4, 7.5 t truck on a {:.0} % hill: {:.0} km/h, {gear}{}",
                100.0 * r.hill,
                r.road,
                if r.braked { ", braked" } else { "" }
            ),
            if r.broken { Tone::Bad } else { Tone::Plain },
        ),
        (
            format!(
                "engine {:.0} rpm, {:.0} N·m, accelerator {:.0} %{}{clash}",
                r.engine_rpm,
                r.engine_torque,
                100.0 * t.accelerator(),
                if r.stalled { ", stalled" } else { "" }
            ),
            if r.stalled { Tone::Bad } else { Tone::Plain },
        ),
        (
            format!(
                "clutch {state}{oil}: face {:.0} °C, worn {:.2} of 1.50 mm a side, holds {:.0} N·m",
                r.face,
                r.worn * 1e3,
                r.holds
            ),
            tone,
        ),
        (
            format!(
                "pedal {:.0} % down{}, {:.0} N on it{}, clamp {:.1} kN, slipping {:.0} rpm, carrying {:.0} N·m, hub twisted {:.0}°",
                100.0 * r.pedal,
                if r.riding { ", ridden" } else { "" },
                r.leg.0,
                if r.leg.2 { format!(" with {:.1} bar to help", r.leg.1) } else { String::new() },
                r.clamp / 1e3,
                r.slip.abs(),
                r.torque,
                r.hub.to_degrees()
            ),
            Tone::Plain,
        ),
        (
            format!(
                "prop shaft {prop}, {:.0} rpm{}",
                r.output_rpm,
                if r.bearing { "" } else { ", its centre bearing out" }
            ),
            match r.prop {
                Whirling::Straight => Tone::Plain,
                Whirling::Shaking => Tone::Busy,
                Whirling::Bent | Whirling::Gone => Tone::Bad,
            },
        ),
        oil_line(&r),
        brake_line(&r),
        {
            let (smeared, _, loose) = r.mirror;
            let clamps = if loose { ", its clamps LOOSE" } else { "" };
            // An eye tells 0.3 mrad, a minute of arc.
            let sees = if smeared > 1.0 { "a BLUR" } else { "clear" };
            (
                format!("mirror {sees}, its image shaken {smeared:.1} mrad{clamps}"),
                if smeared > 1.0 { Tone::Busy } else { Tone::Plain },
            )
        },
    ]
}

/// Its gearbox's valves, and what comes of a bad one.
fn valve_line(gearing: Gearing, v: &ValveReading) -> (String, Tone) {
    let fed = |s: Solenoid| match s {
        Solenoid::Sound => "sound",
        Solenoid::Shut => "JAMMED SHUT",
        Solenoid::Open => "JAMMED OPEN",
        Solenoid::Leaks(_) => "its cylinder LEAKS",
    };
    let [first, second] = v.fed;
    let sound = v.fed == [Solenoid::Sound; 2];
    let line = match gearing {
        Gearing::Automatic => {
            let limps = if v.limps { "; LIMPING on the gears it has left" } else { "" };
            format!(
                "solenoids: clutch A {}, brake C {}; its packs burn {:.1} kW{limps}",
                fed(first),
                fed(second),
                v.burns.iter().sum::<f64>() / 1e3
            )
        }
        Gearing::Belt => {
            let [slides, deep] = v.belt;
            format!(
                "pulleys' cylinders {}; the belt slides {slides:.1} m/s, has scored them {:.1} µm",
                fed(first),
                1e6 * deep
            )
        }
        Gearing::Twin => "two dry clutches, no valves to jam".to_owned(),
    };
    (line, if sound { Tone::Plain } else { Tone::Bad })
}

/// Bench 4's car and its box.
pub(super) fn car_lines(c: &CarRig) -> Vec<(String, Tone)> {
    let r = c.reading();
    let gear = r.gear.map_or_else(|| format!("ratio {:.2}", r.ratio), |g| format!("gear {g}, ratio {:.2}", r.ratio));
    let lever = match (c.lever(), r.parked) {
        (Lever::Park, true) => "in park, its pawl home",
        (Lever::Park, false) => "in park, no pawl home",
        (Lever::Drive, _) => "in drive",
    };
    let timing = match r.timing {
        (false, false) => ("", false),
        (true, _) => ("; TIMING BELT GONE", true),
        (false, true) => ("; VALVES BENT", true),
    };
    vec![
        (
            format!(
                "bench 4, a car with a {}: {:.0} km/h on a {:.0} % hill",
                c.gearing().name(),
                r.road,
                100.0 * r.hill
            ),
            Tone::Plain,
        ),
        (
            format!(
                "engine {:.0} rpm, box in {:.0} rpm{}, accelerator {:.0} %, {:.0} g of fuel",
                r.rpm.0,
                r.rpm.1,
                if r.locked { ", converter locked up" } else { "" },
                100.0 * c.accelerator(),
                r.fuel
            ),
            if r.locked { Tone::Good } else { Tone::Plain },
        ),
        (
            format!("{lever}; {gear}{}{}", if r.changing { ", changing" } else { "" }, timing.0),
            if timing.1 {
                Tone::Bad
            } else if r.changing {
                Tone::Busy
            } else {
                Tone::Plain
            },
        ),
        valve_line(c.gearing(), &r.valves),
        (
            format!("pushed with {:.0} N, tyres {:.0} % faster than the road", r.push, 100.0 * r.spin.max(0.0)),
            if r.spin > 0.2 { Tone::Bad } else { Tone::Plain },
        ),
        (
            format!(
                "brakes: foot {:.0} N, vacuum {:.2} bar adds {:.1} kN, line {:.0} bar, holds {:.1} kN",
                r.brakes.foot,
                r.brakes.vacuum / 1e5,
                r.brakes.air / 1e3,
                r.brakes.line / 1e5,
                r.brakes.holds / 1e3
            ),
            if r.brakes.foot > 0.0 && r.brakes.holds < 20.0 * r.brakes.foot { Tone::Bad } else { Tone::Plain },
        ),
        fluid_line(&r.brakes),
        sparks_line(&r.misfires),
        cab_line(&r.climate),
    ]
}

/// The car's brakes past the pedal: its discs, its fluid and its lines.
fn fluid_line(b: &BrakeReading) -> (String, Tone) {
    let [front, rear] = b.discs;
    let [fluid, boils] = b.fluid;
    let floor = if b.pedal.1 { ", ON THE FLOOR" } else { "" };
    let pipe =
        if b.burst.0 { format!("; its REAR PIPE HAS BURST, {:.0} cm³ lost", 1e6 * b.burst.1) } else { String::new() };
    let warp = if b.warp > 0.0 { format!("; a disc WARPED {:.2} mm", 1e3 * b.warp) } else { String::new() };
    let stuck = if b.stuck > 0.0 {
        let [left, right] = b.sides.map(|n| 1e-3 * n);
        format!("; its front left piston has RUSTED FAST: {left:.1} kN on the left, {right:.1} on the right")
    } else {
        String::new()
    };
    let line = format!(
        "pedal {:.0} mm down{floor}; discs {front:.0} °C in front, {rear:.0} behind; fluid {fluid:.0} °C, boils at {boils:.0}{pipe}{warp}{stuck}",
        1e3 * b.pedal.0
    );
    (
        line,
        if b.pedal.1 || b.burst.0 || b.stuck > 0.0 || b.warp > 0.0 || fluid > boils { Tone::Bad } else { Tone::Plain },
    )
}

/// What the car's plugs ask and have, and the air it sucks in past its throttle.
fn sparks_line(m: &Misfires) -> (String, Tone) {
    let [needs, has] = m.spark;
    let seats = if m.seats > 1e-4 { format!("; valve seats {:.2} mm back", 1e3 * m.seats) } else { String::new() };
    let line = format!(
        "sparks: {:.0} % miss, {needs:.0} kV asked of {has:.0}, gap {:.2} mm; charge at λ {:.2}{}{seats}",
        100.0 * m.share,
        1e3 * m.gap,
        m.lambda,
        if m.leak > 0.0 { ", FALSE AIR in" } else { "" }
    );
    (line, if m.share > 0.01 || m.leak > 0.0 || m.seats > 3e-4 { Tone::Bad } else { Tone::Plain })
}

/// The car's cab, and what cools it.
fn cab_line(r: &ClimateReading) -> (String, Tone) {
    let cab = format!("cab {:.0} °C, {:.0} % damp", r.within.air.to_celsius(), 100.0 * r.within.humidity);
    let Some(c) = r.cooler else { return (cab, Tone::Plain) };
    let [low, high] = c.pressures.map(|p| p.value() / 1e5);
    let clutch = if c.engaged { "in" } else { "out" };
    let glass = if c.clear < 0.95 { ", bubbles in its sight glass" } else { "" };
    let line = format!(
        "{cab}; compressor {clutch}, {low:.1} and {high:.1} bar, takes {:.1} kW for {:.0} N·m{glass}",
        c.heat[0].value() / 1e3,
        c.torque.value(),
    );
    (line, if c.clear < 0.95 { Tone::Bad } else { Tone::Plain })
}

/// Bench 4's articulated truck: its box and what its controller does.
pub(super) fn artic_lines(a: &Artic) -> Vec<(String, Tone)> {
    let r = a.reading();
    let (split, main, range) = place(r.gear - 1);
    let does = match r.phase {
        Phase::Waiting => "standing, clutch open",
        Phase::Away => "pulling away on the clutch",
        Phase::Driving => "in gear",
        Phase::Opening => "opening the clutch",
        Phase::Matching => "in neutral, matching speeds",
        Phase::Closing => "closing the clutch",
    };
    let bad = |b: bool| if b { Tone::Bad } else { Tone::Plain };
    vec![
        (format!("bench 4, 40 t truck on a {:.0} % hill: {:.0} km/h", 100.0 * r.hill, r.road), Tone::Plain),
        (
            format!(
                "engine {:.0} rpm, {:.0} N·m, accelerator {:.0} %",
                r.engine.0,
                r.engine.1,
                100.0 * a.accelerator()
            ),
            Tone::Plain,
        ),
        (
            format!(
                "gear {} of 12 (main {}, splitter {}, range {}): {does}",
                r.gear,
                main + 1,
                if split == 0 { "low" } else { "high" },
                if range == 1 { "low" } else { "high" }
            ),
            if matches!(r.phase, Phase::Driving | Phase::Waiting) { Tone::Good } else { Tone::Busy },
        ),
        (
            format!(
                "{} changes, the last broke the drive for {:.2} s; {}",
                r.changes,
                r.change,
                if r.brake { "clutch brake good" } else { "CLUTCH BRAKE WORN OUT" }
            ),
            bad(!r.brake),
        ),
        (
            if r.air {
                "box air 8.5 bar".to_owned()
            } else if r.ice.value() > 0.0 {
                format!("{:.0} g OF ICE IN ITS VALVES: the splitter and range stay where they are", 1e3 * r.ice.value())
            } else {
                "BOX AIR 4.0 bar: the splitter and range stay where they are".to_owned()
            },
            bad(!r.air),
        ),
    ]
}

/// The oils in its gearbox and its axle.
fn oil_line(r: &TruckReading) -> (String, Tone) {
    let ([gears, axle], [box_drag, axle_drag], full) = r.oils;
    let inside = r.inside;
    let teeth =
        if inside.scuffed > 0.0 { format!(", teeth {:.0} % SCUFFED", 100.0 * inside.scuffed) } else { String::new() };
    let level = match (inside.seized, full < 0.5) {
        (true, _) => ", a bearing WELDED: T fits a new box".to_owned(),
        (_, true) => format!(", its oil OUT: shafts {:.0} °C, flanks {:.0}{teeth}", inside.shafts, inside.flanks),
        _ if r.seeps > 0.0 => format!(", {:.0} % full, LOSES {:.2} L/min by its seal", 100.0 * full, r.seeps),
        _ => teeth,
    };
    let line =
        format!("gearbox {gears:.0} °C, drags {box_drag:.1} N·m{level}; axle {axle:.0} °C, drags {axle_drag:.1} N·m");
    let tone = if full < 0.5 || gears > 120.0 || inside.scuffed > 0.0 || r.seeps > 0.0 {
        Tone::Bad
    } else if gears < 0.0 {
        Tone::Busy
    } else {
        Tone::Plain
    };
    (line, tone)
}

/// The brakes, their fluid and the retarder.
fn brake_line(r: &TruckReading) -> (String, Tone) {
    let [discs, fluid, rotors] = r.brakes;
    let held =
        r.held.map_or_else(String::new, |v| format!("held to {v:.0} km/h with {:.0} % of them; ", 100.0 * r.foot));
    let boiled = if r.boiled { " BOILED, no pedal" } else { "" };
    let retarder = match r.slower {
        Some(Slower::Oil) => format!("oil retarder {:.0} N·m, engine water {:.0} °C", r.retarded, r.water),
        Some(by @ (Slower::Flap | Slower::Valves)) => {
            let what = if by == Slower::Flap { "exhaust flap" } else { "compression release" };
            let (torque, bar) = (-r.engine_torque, r.exhaust / 1e5);
            format!("{what}: engine holds back {torque:.0} N·m, exhaust {bar:.1} bar; engine water {:.0} °C", r.water)
        }
        _ => {
            let w = r.wiring;
            format!(
                "retarder {:.0} N·m, {rotors:.0} °C, coils {:.0} A at {:.0} °C off {:.1} V, batteries {:.0} %; engine water {:.0} °C",
                r.retarded,
                w.coils,
                w.hot,
                w.bus,
                100.0 * w.left,
                r.water
            )
        }
    };
    let charging = if r.wiring.brushes > 0.9 { "; its alternator's BRUSHES are worn out" } else { "" };
    let line = format!("brakes {held}discs {discs:.0} °C, fluid {fluid:.0} °C{boiled}; {retarder}{charging}");
    let tone = if r.boiled || r.water > 108.0 {
        Tone::Bad
    } else if discs > 300.0 {
        Tone::Busy
    } else {
        Tone::Plain
    };
    (line, tone)
}
