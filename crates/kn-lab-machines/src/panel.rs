//! The panel (F3): what the bench shows, the frame's time, a scene's budget in green or red, and the keys. Its lines
//! are [`lines`], a plain function of the lab the tests read.

use bevy::prelude::*;
use bevy::text::FontSize;
use kn_stress::bench::resident_mb;
use kn_stress::machines::cold::{ColdStart, Help, Jumping, Phase};
use kn_stress::machines::farm::{Farm, Sharing, Trip};
use kn_stress::machines::scenes::{MachineKind, MachineScene};
use kn_stress::machines::tractor::Tractor;
use kn_stress::machines::unit::TransmissionReading;

use crate::palette::{self, Tone};
use crate::sim::{Lab, Rig};

mod air;
mod electric;
mod elevator;
mod express;
mod helped;
mod hoist;
mod hydraulics;
mod mowing;
mod night;
mod offroad;
mod petrol;
mod scooter;
mod searchlight;
mod standby;
mod stations;
mod stepless;
#[cfg(test)]
mod tests;
mod truck;
mod turbine;
mod yard;

/// Lines the panel holds.
const LINES: usize = 16;

/// The panel.
#[derive(Component)]
pub(crate) struct Panel;

/// One of its lines.
#[derive(Component)]
pub(crate) struct PanelLine(usize);

pub(crate) fn spawn(mut commands: Commands) {
    let plain = palette::colour(palette::text(Tone::Plain));
    commands
        .spawn((
            Panel,
            Text::new(""),
            TextFont { font_size: FontSize::Px(14.0), ..default() },
            TextColor(plain),
            BackgroundColor(Color::srgba(0.0, 0.0, 0.0, 0.88)),
            Node {
                position_type: PositionType::Absolute,
                top: px(8.0),
                right: px(8.0),
                max_width: percent(82.0),
                padding: UiRect::all(px(6.0)),
                ..default()
            },
        ))
        .with_children(|p| {
            for i in 0..LINES {
                p.spawn((
                    PanelLine(i),
                    TextSpan::new(""),
                    TextFont { font_size: FontSize::Px(14.0), ..default() },
                    TextColor(plain),
                ));
            }
        });
}

/// Average and worst of `xs`.
fn avg_worst(xs: impl Iterator<Item = f64> + Clone) -> (f64, f64) {
    let n = xs.clone().count().max(1);
    let sum: f64 = xs.clone().sum();
    (sum / f64::from(u32::try_from(n).unwrap_or(u32::MAX)), xs.fold(0.0, f64::max))
}

/// A scene's budget at a scale, ms: the machines' average, and at 1× the machines' worst and the whole's average and
/// worst.
fn budget(kind: MachineKind, scale: usize) -> (f64, Option<(f64, f64, f64)>) {
    let b = kind.budget();
    match scale {
        1 => (b.machines.0, Some((b.machines.1, b.total.0, b.total.1))),
        2 => (b.scaled[0], None),
        4 => (b.scaled[1], None),
        _ => (b.scaled[2], None),
    }
}

/// Bench 1's lines.
fn cold_lines(c: &ColdStart) -> Vec<(String, Tone)> {
    let (s, r) = (c.settings(), c.reading());
    let (word, tone) = match r.phase {
        Phase::Glowing => ("glowing", Tone::Busy),
        Phase::Cranking => ("cranking", Tone::Busy),
        Phase::Running => ("running", Tone::Good),
        Phase::Failed => ("failed to start", Tone::Bad),
    };
    let mut out = vec![
        (
            format!(
                "bench 1, cold start: {:.0} °C, {} batter{} at {:.0} %, glow plugs {}",
                s.celsius,
                s.batteries,
                if s.batteries == 1 { "y" } else { "ies" },
                100.0 * s.charge,
                match (s.glow, s.after_glow) {
                    (false, _) => "off".to_owned(),
                    (true, after) if after > 0.0 => {
                        format!("on, and {after:.0} s after it runs{}", if c.glows() { ": GLOWING" } else { "" })
                    }
                    _ => "on".to_owned(),
                }
            ),
            Tone::Plain,
        ),
        (format!("{word} at {:.1} s: {:.0} rpm, rack {:.2}", r.time, r.rpm, r.rack), tone),
        (
            format!(
                "battery {:.2} V{}, {:.0} A; starter {:.0} A, {:.0} N·m on the crank",
                r.volts,
                if r.least_volts.is_finite() {
                    format!(" (least {:.2} V cranking)", r.least_volts)
                } else {
                    String::new()
                },
                r.amps,
                r.starter_amps,
                r.starter_torque
            ),
            Tone::Plain,
        ),
        (
            format!(
                "starter {}, armature {:.0} °C, brushes {:.0} % worn; key {}; fuel {}",
                if r.burnt { "burnt out" } else { "sound" },
                r.starter_celsius,
                100.0 * r.brushes,
                if c.held() { "held round" } else { "let go at 15 s" },
                if c.fuelled() { "on" } else { "cut" }
            ),
            if r.burnt || r.brushes >= 1.0 { Tone::Bad } else { Tone::Plain },
        ),
        (
            format!(
                "earth strap {:.0} winters on salted roads: {:.1} mΩ, {:.0} W in it",
                s.strap_years,
                r.strap.0 * 1e3,
                r.strap.1
            ),
            if r.strap.0 > 5e-3 { Tone::Bad } else { Tone::Plain },
        ),
        (format!("intake air {:.1} K from the atmosphere", r.intake), Tone::Plain),
    ];
    out.extend(c.jumping().filter(|j| j.help != Help::None || j.blown).map(leads_line));
    out
}

/// What jump leads do.
fn leads_line(j: Jumping) -> (String, Tone) {
    let which = match j.help {
        Help::None => "jump leads off",
        Help::Stout => "25 mm² jump leads",
        Help::Thin => "10 mm² jump leads",
        Help::Crossed => "jump leads CROSSED",
        Help::Module => "a start module of supercapacitors",
    };
    let mut line = format!(
        "{which}: {:.0} A from what stands at {:.1} V, {:.1} V lost in them, {:.0} °C{}",
        j.amps,
        j.donor,
        j.lost,
        j.celsius,
        if j.ran { ", their jackets RUN OFF" } else { "" }
    );
    if j.help == Help::Module {
        line.push_str(&format!(", its cells {:.2} to {:.2} V", j.cells.0, j.cells.1));
    }
    if j.blown {
        line.push_str("; the alternator's main fuse is blown");
    }
    (line, if j.blown || j.ran { Tone::Bad } else { Tone::Plain })
}

/// Bench 2's lines.
fn farm_lines(f: &Farm, sharing: Sharing) -> Vec<(String, Tone)> {
    let r = f.reading();
    let sharing = match (sharing, f.line_cut()) {
        (Sharing::Droop, _) => "on droop",
        (Sharing::Line, None) => "over the load-share line",
        (Sharing::Line, Some(_)) => "their load-share line CUT",
    };
    let mut out = vec![(
        format!(
            "bench 2, gensets {sharing}: bus {:.3} Hz, {:.3} pu, load {:.0} % of a set",
            r.hertz,
            r.volts,
            100.0 * r.load
        ),
        Tone::Plain,
    )];
    for (k, set) in f.sets().iter().enumerate() {
        let s = set.reading();
        out.push((
            format!(
                "set {}: {} {:.0} rpm, {:.1} kW, {:.1} kvar, field {:.2}, rack {:.2}, boost {:.2} bar",
                k + 1,
                match (s.closed, s.trip) {
                    (true, _) => "on the bus,",
                    (false, None) => "off the bus,",
                    (false, Some(Trip::ReversePower)) => "tripped on reverse power,",
                    (false, Some(Trip::LossOfField)) => "tripped on its lost field,",
                    (false, Some(Trip::OutOfStep)) => "tripped out of step,",
                    (false, Some(Trip::OverVoltage)) => "tripped on too many volts,",
                    (false, Some(Trip::UnderVoltage)) => "tripped on too few volts,",
                    (false, Some(Trip::OverFrequency)) => "tripped on overspeed,",
                    (false, Some(Trip::UnderFrequency)) => "tripped on underspeed,",
                },
                s.rpm,
                s.power / 1e3,
                s.reactive / 1e3,
                s.field,
                s.rack,
                s.boost
            ),
            match (s.trip, s.closed && s.fuelled && set.excited() && set.sensed()) {
                (Some(_), _) => Tone::Bad,
                (None, true) => Tone::Good,
                (None, false) => Tone::Plain,
            },
        ));
        let w = s.warmth;
        let [winding, frame, bearing] = w.celsius;
        out.push((
            format!(
                "set {}'s alternator: winding {winding:.0} °C{}, frame {frame:.0}, bearing {bearing:.0}{}",
                k + 1,
                if w.burnt { " BURNT THROUGH" } else { "" },
                if w.seized { " SEIZED" } else { "" }
            ),
            if w.burnt || w.seized {
                Tone::Bad
            } else if winding > 150.0 || bearing > 100.0 {
                Tone::Busy
            } else {
                Tone::Plain
            },
        ));
    }
    if let Some((k, scope)) = r.scope {
        out.push((
            format!(
                "synchroscope, set {}: {:.1}°, slip {:.3} Hz, voltage {:+.2} %",
                k + 1,
                scope.angle.value().to_degrees(),
                scope.slip.value(),
                100.0 * scope.voltage
            ),
            Tone::Busy,
        ));
    }
    out
}

/// Bench 4's lines.
fn tractor_lines(t: &Tractor, dyno_load: u8) -> Vec<(String, Tone)> {
    let r = t.reading();
    let loader = r.transmission.is_some_and(|g| g.converter);
    let mut out = vec![
        (
            format!(
                "bench 4, {} on the dyno: group {} range {}, {:.2}:1{}",
                if loader { "a loader's converter and powershift" } else { "powershift" },
                r.group,
                r.range,
                r.ratio,
                if r.shifting { ", shifting under load" } else { "" }
            ),
            if r.shifting { Tone::Busy } else { Tone::Plain },
        ),
        (
            format!(
                "engine {:.0} rpm, {:.0} N·m, rack {:.2}, boost {:.2} bar",
                r.engine_rpm, r.engine_torque, r.rack, r.boost
            ),
            Tone::Good,
        ),
        (
            format!(
                "output {:.0} rpm, {:.0} N·m against the dyno's {:.0} % of the {}",
                r.output_rpm,
                r.output_torque,
                10.0 * f64::from(dyno_load),
                if loader { "bank" } else { "plough" }
            ),
            Tone::Plain,
        ),
    ];
    if let Some(g) = r.transmission {
        out.extend(transmission_lines(&g, r.taken));
    }
    let f = r.finals;
    let state = match (f.seized, f.scuffed > 0.0, f.open) {
        (true, ..) => "SEIZED".to_owned(),
        (_, true, _) => format!("its teeth {:.0} % SCUFFED", 100.0 * f.scuffed),
        (.., (_, true)) => "its drain plug is out".to_owned(),
        (.., (true, _)) => "its seal is torn".to_owned(),
        _ => "sound".to_owned(),
    };
    out.push((
        format!(
            "left final drive: {:.0} % full at {:.0} °C, loses {:.2} L/min, gears {:.0} °C; {state}",
            100.0 * f.oil.1,
            f.oil.0,
            f.loses,
            f.gears.0
        ),
        if f.seized || f.scuffed > 0.0 {
            Tone::Bad
        } else if f.open == (false, false) {
            Tone::Plain
        } else {
            Tone::Busy
        },
    ));
    out
}

/// The loader's converter, or how far the tractor's shuttle pack is `taken` up, and the oil.
fn transmission_lines(g: &TransmissionReading, taken: f64) -> [(String, Tone); 2] {
    let state = match (g.holding, g.shut, g.allowed) {
        (true, ..) => "locked up",
        (false, true, _) => "locking up, slipping",
        (false, false, true) => "open",
        (false, false, false) => "open, its lock-up switched off",
    };
    let converter =
        format!("converter: turbine at {:.2} of the pump, {state}; {:.1} kW into the oil", g.ratio, g.heat / 1e3);
    let pack = format!(
        "shuttle pack at {:.0} % of its pressure, {:.0} % of the engine's speed through it; {:.1} kW into the oil",
        100.0 * taken,
        100.0 * g.ratio,
        g.heat / 1e3
    );
    let first = if g.converter { converter } else { pack };
    let slips = !g.holding && (g.converter || g.ratio < 0.99);
    let oil = format!(
        "transmission oil {:.0} °C at {:.1} bar, {:.2} % of its life gone{}{}",
        g.celsius,
        g.bar,
        100.0 * g.aged,
        if g.blocked { ", cooler blocked" } else { "" },
        if g.hot { ": TOO HOT, ease off" } else { "" }
    );
    [(first, if slips { Tone::Busy } else { Tone::Good }), (oil, if g.hot { Tone::Bad } else { Tone::Plain })]
}

/// The bench's own lines.
fn bench_lines(lab: &Lab) -> Vec<(String, Tone)> {
    match &lab.rig {
        Rig::Cold(c) => cold_lines(c),
        Rig::Mounted(m) => stations::mounted_lines(m),
        Rig::Troubled(e) => stations::troubled_lines(e, lab.trouble, lab.hurry()),
        Rig::Mower(m) => stations::mower_lines(m, lab.hurry()),
        Rig::Turbine(s) => turbine::turbine_lines(s),
        Rig::Petrol(s) => petrol::petrol_lines(s),
        Rig::Farm(f) => farm_lines(f, lab.sharing),
        Rig::Motor(m) => electric::motor_lines(m),
        Rig::Workshop(w) => electric::workshop_lines(w),
        Rig::Saw(s) => stations::saw_lines(s),
        Rig::Main(m) => stations::main_lines(m),
        Rig::Hoist(h) => hoist::lines(h),
        Rig::Axle(a) => electric::axle_lines(a),
        Rig::Tractor(t) => tractor_lines(t, lab.dyno_load),
        Rig::Split(a) => stations::split_lines(a, lab.diff),
        Rig::Pto(p) => stations::pto_lines(p),
        Rig::Truck(t) => truck::truck_lines(t),
        Rig::Artic(a) => truck::artic_lines(a),
        Rig::Car(c) => truck::car_lines(c),
        Rig::Air(s) => air::air_lines(s),
        Rig::Splitter(s) => hydraulics::splitter_lines(s),
        Rig::Standby(s) => standby::standby_lines(s),
        Rig::Yard(y) => yard::yard_lines(y),
        Rig::Searchlight(s) => searchlight::searchlight_lines(s),
        Rig::Express(e) => express::express_lines(e),
        Rig::Backhoe(b) => hydraulics::backhoe_lines(b),
        Rig::Offroad(o) => offroad::lines(o),
        Rig::TailLift(t) => hydraulics::tail_lift_lines(t),
        Rig::Elevator(e) => elevator::elevator_lines(e),
        Rig::Mowing(m) => mowing::mowing_lines(m),
        Rig::Night(c) => night::night_lines(c),
        Rig::Helped(h) => helped::helped_lines(h),
        Rig::Stepless(s) => stepless::stepless_lines(s),
        Rig::Scooter(s) => scooter::scooter_lines(s),
        Rig::Cells(c) => electric::cell_lines(c, lab.warp()),
        Rig::Crank(c) => electric::crank_lines(c, lab.warp()),
        Rig::Wagons(p) => stations::wagon_lines(p),
        Rig::Scene(s) => scene_lines(lab, s),
        Rig::Broken => vec![("the bench could not be built".to_owned(), Tone::Bad)],
    }
}

/// Bench 6's lines: the scene, what it holds, and its time against its budget.
fn scene_lines(lab: &Lab, scene: &MachineScene) -> Vec<(String, Tone)> {
    let (kind, scale) = lab.scene;
    let mut out = vec![(format!("bench 6, scene {} ×{scale}", kind.name()), Tone::Plain)];
    match scene {
        MachineScene::Fleet(f) => {
            let r = f.reading();
            out.push((
                format!("cranks {:.0} to {:.0} rpm, {} group steps under load", r.rpm.0, r.rpm.1, r.shifts),
                if r.finite { Tone::Good } else { Tone::Bad },
            ));
        }
        MachineScene::Ground(g) => {
            let r = g.reading();
            out.push((
                format!(
                    "pass {}: cranks {:.0} to {:.0} rpm, {:.2} to {:.2} m/s, pull {:.1} to {:.1} kN, {} group steps",
                    r.passes,
                    r.rpm.0,
                    r.rpm.1,
                    r.speed.0,
                    r.speed.1,
                    r.pull.0 / 1e3,
                    r.pull.1 / 1e3,
                    r.shifts
                ),
                if r.finite { Tone::Good } else { Tone::Bad },
            ));
        }
        MachineScene::Gensets(g) => {
            let r = g.farm().reading();
            out.push((format!("bus {:.3} Hz, {:.3} pu, load {:.0} %", r.hertz, r.volts, 100.0 * r.load), Tone::Good));
        }
        MachineScene::Yard(y) => {
            let r = y.reading();
            out.push((
                format!(
                    "EV cells {:.3} to {:.3} V; cold-crank least {:.2} V; {} wagons rolling",
                    r.cells.0, r.cells.1, r.cranking, r.rolling
                ),
                Tone::Good,
            ));
        }
    }
    let machines = avg_worst(lab.frames.iter().map(|f| f.machines));
    let total = avg_worst(lab.frames.iter().map(|f| f.total));
    let (average, at_one) = budget(kind, scale);
    let pass = |ok: bool| if ok { Tone::Good } else { Tone::Bad };
    out.push((format!("machines average {:.2} ms of {average:.2}", machines.0), pass(machines.0 <= average)));
    if let Some((worst, whole, whole_worst)) = at_one {
        out.push((format!("machines worst   {:.2} ms of {worst:.2}", machines.1), pass(machines.1 <= worst)));
        out.push((
            format!("whole {:.2} ms of {whole:.2}, worst {:.2} of {whole_worst:.2}", total.0, total.1),
            pass(total.0 <= whole && total.1 <= whole_worst),
        ));
    }
    out.push((ram_line(kind, scale, resident_mb()), Tone::Plain));
    out
}

/// The process's resident memory, MB, against the scene's own budget where §5.2 gives one (1× and 8×). The lab's
/// renderer is in the figure and not in the budget, so the line is information, not a verdict.
fn ram_line(kind: MachineKind, scale: usize, now: f64) -> String {
    let ram = kind.budget().ram;
    let budget = match scale {
        1 => format!(", the scene's budget alone {:.0} MB", ram.0),
        8 => format!(", the scene's budget alone {:.0} MB", ram.1),
        _ => String::new(),
    };
    format!("RAM {now:.0} MB resident, the renderer included{budget}")
}

/// The panel's lines.
pub(crate) fn lines(lab: &Lab) -> Vec<(String, Tone)> {
    let mut out = bench_lines(lab);
    if !matches!(lab.rig, Rig::Scene(_)) {
        let total = avg_worst(lab.frames.iter().map(|f| f.total));
        out.push((format!("frame {:.2} ms, worst {:.2} ({} frames)", total.0, total.1, lab.frames.len()), Tone::Plain));
    }
    if !lab.note.is_empty() {
        out.push((lab.note.clone(), Tone::Busy));
    }
    let keys = match &lab.rig {
        Rig::Cold(_) => {
            "Tab station  [ ] temperature  B batteries  C charge  G glow  F earth strap  J jump leads  Enter key  K hold it  U fuel  N brushes"
        }
        Rig::Troubled(_) => {
            "Tab station  Enter key  - = brake  Up Down trouble  J make it happen  F intake flap  T faster"
        }
        Rig::Mower(_) => {
            "Tab station  Enter cord or let go  - = grass  J mat or wipe the screen  F shroud  U hose it down  K old or new plug  N gum up its governor  T faster"
        }
        Rig::Turbine(_) => {
            "Tab station  Enter start or shut its fuel  - = brake  T lever  [ ] day  C battery  G fuel early  J bird  K too much fuel  P too little  \
             U its speed's shaft  O trip  N shear its coupling"
        }
        Rig::Petrol(_) => {
            "Tab station  Enter key  - = throttle  Up Down speed  C fuel  U the other engine  K rest half of it or not  N kill a plug  J crack its manifold  \
             [ ] a cold night or a mild day  G block heater  X new catalyst"
        }
        Rig::Mounted(_) => {
            "Tab station  Enter key  T throttle  - = load  [ ] mounts  N old mounts  K tear one  Up Down engine"
        }
        Rig::Standby(_) => {
            "Tab station  Enter the mains out or back  - = what runs into the pit  U the panel off the UPS  K the set's tank dry  F its bank's contactors  X the bank by hand  H the works at night"
        }
        Rig::Express(_) => {
            "Tab station  - = speed  Enter pantograph down or up  O its breaker  H another line  N worn strips  X new strips  K leaking bellows"
        }
        Rig::Searchlight(_) => {
            "Tab station  - = the jack  Up Down the turntable  N dirt on its rings  U its plug  H a bad road  \
             Enter another weight  J its limit switches  K ice on its rod  C its lamp's switch  L a small relay  B its nights  X mend"
        }
        Rig::Yard(_) => {
            "Tab station  Enter the yard's breaker  O the board's  - = the drive  N drop a spanner  J the relay's setting  \
             H maintenance switch  U the other bank  K lightning near the feeder  F a lead off the relay  X new cans"
        }
        Rig::Farm(_) => {
            "Tab station  - = load  Enter synchronise  F force it on  K its fuel  X its field  N its sensing lead  P its air  J its bearing's grease  O open  H sharing  U cut the line"
        }
        Rig::Motor(_) => {
            "Tab station  Enter start or stop  P lose a phase  J jam  K no overload trip  O dust in its heat sink  H slip  N another motor  U unearth its supply  D chafe its cable"
        }
        Rig::Hoist(_) => "Tab station  - = down or up  J burn out its resistor  N oil on its brake  Enter reset it",
        Rig::Workshop(_) => {
            "Tab station  Enter switch  P capacitor  C run capacitor  K its switch  J jam  U protector  D the drum  X its cut-out  [ ] push it  \
             - = the tap on its tank  N its unloading valve  G carbon on its valves"
        }
        Rig::Axle(_) => {
            "Tab station  - = accelerator  U unplug  Enter plug in  K spoil pre-charge  J wet the pack  N crush its cable  X mend  \
             G inverter  P its coolant pump  T tow  H hotter  O a truck's fuse"
        }
        Rig::Tractor(_) => {
            "Tab station  Enter tractor or loader  - = load  Up Down shift  K lock-up, inching pedal  P cooler  N its final drive's seal  D its drain plug"
        }
        Rig::Split(_) => "Tab station  Up Down differential",
        Rig::Pto(_) => "Tab station  Enter engage or brake the PTO  J jam  Up Down limiter  N a winter's rust",
        Rig::Truck(_) => {
            "Tab station  Up Down gear  F ram it  - = accelerator  J brakes  K ride the clutch  [ ] hill  \
             H hold the speed  P retarder  U brakes anew  O its crank's seal  N wear  D 20 hours of this pull  B prop bearing  G heavy clutch  C its air  L a frosty night  T its gearbox's seal, then its oil out  M mirror's clamps  Z flat batteries  X mend  Enter starter"
        }
        Rig::Car(_) => {
            "Tab station  Up Down gearbox  Enter park or drive  - = accelerator  [ ] hill  J brakes  B key  O cooler  \
             G hole its condenser  N part its timing belt  U a puddle  K worn plugs  F soft valve seats  L a perished hose  X mend  \
             H hold this speed on the pedal  D old brake fluid  Z salted winters on its brake pipe  C its caliper's torn boot  P its gearbox's valves"
        }
        Rig::Air(_) => {
            "Tab station  Enter start or stop  - = breakers  P do the nut up  J undo it  B rust it  C oil it  U the wrench's other hose  \
             N its air's unit  X drain its bowl  H a frosty night  G stick its regulator  O its safety valve  \
             K three years undrained"
        }
        Rig::Splitter(_) => {
            "Tab station  Enter motor  - = the ram back or out  Up Down another log  J stick the unloading valve  \
             N dust in the tank  U a rag on the strainer  X service it  H a solenoid valve  [ ] a frost, a hot day  \
             K shake its flange's bolts slack, then tight  L a year for its hose, then a new one"
        }
        Rig::Offroad(_) => {
            "Tab station  - = speed  [ ] steer  P four wheels  H low range  J lock the rear  Up Down hill  N ground  U other case  Enter starter"
        }
        Rig::Backhoe(_) => {
            "Tab station  - = lift  Up Down bucket  [ ] steer  J stabiliser  P breaker  X its coupling  Enter H throttle  \
             N burst a hose  U drain  K fill the bucket  M starter  Z battery, a diode  D fuel it up  F its fuel filter  O lift pump  \
             B its tank  C a cold morning  G its cooling  L its oil"
        }
        Rig::Scooter(_) => {
            "Tab station  Enter engine  - = throttle  Up Down hill  J brakes  H rollers  K tired spring  P a ford  N worn belt  X new belt  U rusted cables  O frozen brake  B frayed brake  G a damp day  C the winter flap"
        }
        rig => later_keys(rig),
    };
    out.push((format!("1\u{2013}6 bench  {keys}  R again  , slower . faster  F3 panel"), Tone::Plain));
    out
}

/// The keys of bench 4's later stations and of benches 5 and 6.
fn later_keys(rig: &Rig) -> &'static str {
    match rig {
        Rig::Stepless(_) => "Tab station  Up Down its lever  Enter stand or go  - = load",
        Rig::Helped(_) => {
            "Tab station  Enter engine  - = its speed  Up Down how fast they turn  H hold it at its stop  J a wet belt  N the next leak  L ice  P creep  X mend it"
        }
        Rig::Night(_) => {
            "Tab station  Enter heater  - = thermostat  J a coat over its outlet  N an empty tank  U flat batteries  H 300 short runs  X scrape it clean"
        }
        Rig::Mowing(_) => {
            "Tab station  Enter PTO  Up Down gear  J a stone  N a bigger one  U the wrong stub  X new knives"
        }
        Rig::Elevator(_) => {
            "Tab station  Enter motor  - = feed  J stick in its boot  P oil  H 2,000 h on  Up take up slack  U tensioner  N crack a link  X new chain  K backstop  O motion switch  B overload relay out  G panels  L dust fan"
        }
        Rig::TailLift(_) => {
            "Tab station  - = down or up  Up Down load  P hand pump  Enter flat battery  U thin cable  N dust in its tank  H a night on"
        }
        Rig::Artic(_) => {
            "Tab station  - = accelerator  [ ] hill  J brakes  O the box's air  N a frosty night  B clutch brake"
        }
        Rig::Cells(_) => "Tab station  Enter duty  K weak  N nail  F barriers  P pump  X reset  T warp",
        Rig::Crank(_) => {
            "Tab station  Enter crank  - = rate  C charger  N a month on  P water  F box  J spark  [ ] bath  T warp"
        }
        Rig::Wagons(_) => "Tab station  - = braking",
        Rig::Saw(_) => {
            "Tab station  Enter throttle  J the bar into the log  P pinch it  K its nose up  U chain brake  N an old crank seal  X mend"
        }
        Rig::Main(_) => {
            "Tab station  Enter slam its valve  J shut it slowly  K an air vessel or none  U open and whole again"
        }
        // Bench 6's scenes, and anything that is still being built.
        _ => "Tab scene  [ ] scale",
    }
}

/// Rewrites the panel; F3 shows and hides it.
pub(crate) fn refresh(
    keys: Res<ButtonInput<KeyCode>>,
    lab: Res<Lab>,
    mut panel: Query<&mut Visibility, With<Panel>>,
    mut spans: Query<(&PanelLine, &mut TextSpan, &mut TextColor)>,
) {
    if keys.just_pressed(KeyCode::F3) {
        for mut v in &mut panel {
            *v = if *v == Visibility::Hidden { Visibility::Inherited } else { Visibility::Hidden };
        }
    }
    let out = lines(&lab);
    for (line, mut span, mut colour) in &mut spans {
        let (text, tone) = out.get(line.0).cloned().unwrap_or((String::new(), Tone::Plain));
        let text = kn_shell::text::ascii(&text);
        span.0 = if line.0 + 1 < out.len() { format!("{text}\n") } else { text };
        colour.0 = palette::colour(palette::text(tone));
    }
}
