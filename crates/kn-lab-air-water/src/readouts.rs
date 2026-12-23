//! What each bench's instruments read, as the panel's lines: what stands on it, what its act does, and the numbers.

use bevy::prelude::Color;
use kn_stress::air_water::{
    Against, Aground, Airstrip, Alongside, Anchorage, Arrival, Balance, Beach, Berthing, BlindFlight, Dive, DiveWing,
    Does, FloatPlane, Ford, Frozen, HURRY, Heaving, Held, Helipad, Inclining, JetBoat, Lane, Leaded, Phase, Rigged,
    RunUp, Runabout, Running, Scan, ScrewStand, SeaWater, Slipway, SternDrive, Tow, Trouble, Tunnel, Twins, Wakes,
    Washout,
};

use crate::panel::{GREEN, PLAIN, RED};
use crate::rig::Rig;

/// A panel line and its colour.
type Line = (String, Color);

/// The lines of the bench on show.
pub(crate) fn lines(rig: &Rig, wind: f64) -> Vec<Line> {
    let (title, lines) = match rig {
        Rig::Tunnel(rig) => tunnel(rig, wind),
        Rig::Helipad(rig) => helipad(rig),
        Rig::Tilt(rig) => tilt(rig),
        Rig::Tow(rig) => tow(rig),
        Rig::Plane(rig) => plane(rig),
        Rig::Wakes(rig) => wakes(rig),
        Rig::Beach(rig) => beach(rig),
        Rig::Airstrip(rig) => airstrip(rig),
        Rig::RunUp(rig) => runup(rig),
        Rig::Blind(rig) => blind(rig),
        Rig::Drive(rig) => drive(rig),
        Rig::SeaWater(rig) => seawater(rig),
        Rig::Alongside(rig) => alongside(rig),
        Rig::Floats(rig) => floats(rig),
        Rig::Dive(rig) => dive(rig),
        Rig::Aground(rig) => aground(rig),
        Rig::Slipway(rig) => slipway(rig),
        Rig::Screw(rig) => screw(rig),
        Rig::Jet(rig) => jet(rig),
        Rig::Barges(rig) => barges(rig),
        Rig::Anchorage(rig) => anchorage(rig),
        Rig::Heaving(rig) => heaving(rig),
        Rig::Ford(rig) => ford(rig),
        Rig::Frozen(rig) => frozen(rig),
        Rig::Washout(rig) => washout(rig),
        Rig::Scene(_) => return Vec::new(),
    };
    let mut out = vec![(format!("{title}\n"), PLAIN)];
    out.extend(lines.into_iter().map(|(text, colour)| (format!("{text}\n"), colour)));
    out
}

/// A plain line.
const fn plain(text: String) -> Line {
    (text, PLAIN)
}

/// A line in green while `good` and in red once not.
const fn judged(text: String, good: bool) -> Line {
    (text, if good { GREEN } else { RED })
}

/// Bench 1's lines.
fn tunnel(rig: &Tunnel, wind: f64) -> (String, Vec<Line>) {
    let (what, lines) = match rig.balance() {
        Balance::Cube { drag, coefficient } => {
            ("a sharp 1 m cube", vec![plain(format!("drag {drag:.0} N, Cd {coefficient:.2}"))])
        }
        Balance::Pole { drag, coefficient, reynolds } => (
            "a smooth round pole, 0.2 m across",
            vec![
                plain(format!("drag {drag:.1} N, Cd {coefficient:.2} at Re {:.2} million", reynolds / 1e6)),
                judged(
                    if coefficient > 0.8 {
                        "its boundary layer is laminar: a wide wake".to_owned()
                    } else {
                        "past its drag crisis: the wake has narrowed".to_owned()
                    },
                    coefficient <= 0.8,
                ),
            ],
        ),
        Balance::Pickup { drag, open, reached } => (
            "a pickup (Enter lifts and shuts its bonnet)",
            vec![
                plain(format!("bonnet {}, drag {drag:.0} N", if open { "up" } else { "shut" })),
                plain(format!("the air above reaches {:.0} % of the engine's top", 100.0 * reached)),
            ],
        ),
        Balance::Wing { lift, drag, coefficient, rigged, downwash } => {
            let how = match rigged {
                Rigged::Clean => "clean, in free air",
                Rigged::Flapped => "its flap 15 degrees down",
                Rigged::Low => "0.6 m over the floor",
            };
            (
                "a 6 m NACA 0012 wing at 5 degrees (Enter: flap, floor, clean)",
                vec![
                    plain(how.to_owned()),
                    plain(format!("lift {lift:.0} N, drag {drag:.0} N, CL {coefficient:.2}, L/D {:.1}", lift / drag)),
                    plain(format!("the floor leaves it {:.0} % of its own downwash", 100.0 * downwash)),
                ],
            )
        }
        Balance::Radiator { coolant, fan, taken, given } => (
            "a radiator and its fan, ten times faster than real time (Enter works the engine)",
            vec![
                judged(format!("coolant {coolant:.1} C, fan {:.0} rev/min", fan * 9.549_3), coolant < 110.0),
                plain(format!("engine gives {:.0} kW, air takes {:.1} kW", given / 1e3, taken / 1e3)),
            ],
        ),
        Balance::Sprung { sway, twist, loaded, leaded } => (
            "a 2 m wing on a flat spar that gives (Enter: lead, a free aileron, lead in that, a cable to it)",
            vec![
                plain(
                    match leaded {
                        Leaded::Bare => "its weight behind its spar",
                        Leaded::Nose => "lead in its nose",
                        Leaded::Loose => "lead in its nose, a free aileron with none",
                        Leaded::Both => "lead in its nose and in its free aileron's",
                        Leaded::Held => "lead in its nose, its aileron held by a cable",
                    }
                    .to_owned(),
                ),
                plain(format!("its tip sways {:.0} mm", 1e3 * sway)),
                twist.map_or_else(
                    || judged("its spar has broken (R stands it again)".to_owned(), false),
                    |twist| {
                        let says =
                            format!("twisted {:.1} degrees, its spar at {:.0} %", twist.to_degrees(), 100.0 * loaded);
                        judged(says, loaded < 0.5)
                    },
                ),
            ],
        ),
    };
    (format!("Bench 1, wind tunnel at {wind:.0} m/s: {what}"), lines)
}

/// Bench 2's lines.
fn helipad(rig: &Helipad) -> (String, Vec<Line>) {
    let title = match rig.lane {
        Lane::Hover => "hover (Enter: near the ground, up again)",
        Lane::Descent => "straight down into its own wake (Enter: fly out, sink again)",
        Lane::EngineOut => "cruise at 150 m (Enter stops the engine)",
        Lane::PushOver => "cruise at 150 m (Enter pushes the nose over until the blades hit the mast)",
        Lane::Post => "hover short of a post (Enter flies its blades into it)",
        Lane::Icing => "cruise in a cloud at -15 C (Enter switches the blades' heaters)",
        Lane::Deck => "over a barge in a 1.5 m swell (Enter lands on her deck, lifts off again)",
        Lane::Dusty => "hover over a dry field (Enter: up out of the dust, down again)",
        Lane::Uneven => {
            "hover with one blade 0.7 degrees and 150 g apart from the other (Enter sets it right, and back)"
        }
    };
    let title = format!("Bench 2, 1.1 t two-bladed helicopter: {title}");
    let Some(i) = rig.instruments() else { return (title, Vec::new()) };
    let r = i.reading;
    let pilot = match i.phase {
        Phase::Hold { height, speed } => format!("holding {height:.0} m at {speed:.0} m/s"),
        Phase::Sink { rate } => format!("sinking at {rate:.0} m/s"),
        Phase::Settle { rate } => format!("coming down on the deck at {rate:.1} m/s"),
        Phase::Down => "down, the collective lowered".to_owned(),
        Phase::Glide => "gliding, engine dead".to_owned(),
        Phase::Flare => "flaring".to_owned(),
        Phase::Cushion => "cushioning the touchdown".to_owned(),
        Phase::PushOver { .. } => "pushing over, weight off the rotor".to_owned(),
    };
    let [collective, sine, cosine] = i.swashplate.map(f64::to_degrees);
    let (blows, gone) = i.damage;
    let ring = 100.0 * r.ring;
    let warning = if r.ring > 0.1 { "  VORTEX RING STATE" } else { "" };
    let mut lines = vec![
        plain(format!("pilot: {pilot}")),
        plain(format!("height {:.1} m, climb {:.1} m/s, ahead {:.1} m/s", r.height, r.climb, r.speed)),
        judged(
            format!("rotor {:.0} %, engine {:.0} %, power {:.0} kW", 100.0 * r.rotor, 100.0 * r.engine, r.power / 1e3),
            r.rotor > 0.9,
        ),
        plain(format!("thrust {:.1} kN, inflow {:.1} m/s", i.thrust / 1e3, i.inflow)),
        plain(format!(
            "collective {collective:.1}, cyclic {cosine:.1} / {sine:.1}, blade flap {:.1} degrees",
            i.flap.to_degrees()
        )),
        plain(format!("the hands hold {:.0} N on the collective, {:.0} N on the stick", i.hands[0], i.hands[1])),
        judged(format!("in its own wake {ring:.0} %{warning}"), r.ring <= 0.1),
    ];
    if blows > 0 || gone {
        let mast = if gone { "BROKEN" } else { "whole" };
        lines.push(judged(format!("blades struck {blows} times, mast {mast}"), false));
    }
    let [up, aside] = i.shakes;
    lines.push(judged(format!("the cabin shakes {up:.2} g up and down, {aside:.2} g sideways"), up.max(aside) < 0.1));
    if let Some((on, thrown, pull, heated)) = i.ice {
        let heaters = if heated { "on" } else { "off" };
        lines.push(plain(format!("ice on the blades {on:.1} kg, thrown off {thrown:.1} kg, heaters {heaters}")));
        lines.push(judged(format!("sideways pull on the hub {pull:.0} N"), pull < 250.0));
    }
    if let Some([seen, breathed]) = rig.browned(30.0) {
        let what = format!("sees {:.0} % of the ground 30 m ahead, breathes {breathed:.2} g/m3 of dust", 100.0 * seen);
        lines.push(judged(what, seen > 0.02));
    }
    (title, lines)
}

/// Bench 3's beach.
fn beach(rig: &Beach) -> (String, Vec<Line>) {
    let title = "Bench 3, a 1 in 20 beach in a 12 m/s wind (Enter: the tide out, and in)".to_owned();
    let surf = rig.surf();
    let [open, most] = surf.height;
    let [out, gone] = [surf.crates, surf.gone].map(|places| places.map(|m| format!("{m:.0}")).join(", "));
    (
        title,
        vec![
            plain(format!("waves {open:.2} m offshore, {most:.2} m at most on the beach")),
            plain(format!("break where it is {:.2} m deep, pile the water {:.2} m up", surf.breaking, surf.setup)),
            plain(format!("the water runs along the beach at up to {:.2} m/s", surf.along)),
            plain(format!("crates {out} m past the waterline, {gone} m along")),
        ],
    )
}

/// Bench 3's tilt test.
fn tilt(rig: &Inclining) -> (String, Vec<Line>) {
    let title = "Bench 3, tilt test: 400 kg winched across a 40 t barge (Enter)".to_owned();
    let Some((heel, found, own)) = rig.found() else { return (title, Vec::new()) };
    let found = found.map_or_else(|| "none with the weight amidships".to_owned(), |gm| format!("{gm:.3} m"));
    (
        title,
        vec![
            plain(format!("weight {:.2} m off the centreline, heel {:.2} degrees", rig.offset(), heel.to_degrees())),
            plain(format!("metacentric height from the heel: {found}")),
            plain(format!("from the box's shape: {own:.3} m")),
        ],
    )
}

/// Bench 3's towing tank.
fn tow(rig: &Tow) -> (String, Vec<Line>) {
    let title = "Bench 3, towing tank: a 24 m Wigley hull (Enter: next speed)".to_owned();
    let Some(r) = rig.resistance() else { return (title, Vec::new()) };
    let [viscous, wave] = r.parts;
    (
        title,
        vec![
            plain(format!("speed {:.2} m/s, Froude number {:.3}", r.speed, r.froude)),
            judged(format!("hull speed {:.2} m/s", r.hull_speed), r.speed < r.hull_speed),
            plain(format!("tow line {:.1} kN", r.pull / 1e3)),
            plain(format!("viscous {:.1} kN (ITTC 1957), waves {:.1} kN", viscous / 1e3, wave / 1e3)),
        ],
    )
}

/// Bench 3's planing boat.
fn plane(rig: &Runabout) -> (String, Vec<Line>) {
    let title = "Bench 3, an 8 m planing boat, 20 degrees of deadrise (Enter: head waves)".to_owned();
    let Some(r) = rig.running() else { return (title, Vec::new()) };
    if let Some(f) = rig.flying() {
        let title =
            "Bench 3, the same boat on foils that cut the surface (Enter: the carriage's next speed)".to_owned();
        let [area, cavitates, aired] = f.foils;
        let flies = f.keel > 0.0;
        let hull = if flies { "clear of the water" } else { "in the water" };
        let lines = vec![
            plain(format!("speed {:.1} m/s, trim {:.1} degrees", r.speed, r.trim.to_degrees())),
            judged(format!("keel {:+.2} m, {hull}", f.keel), flies),
            plain(format!("its foils carry {:.0} % of it on {area:.2} m2", 100.0 * f.carried)),
            plain(format!("the carriage pulls {:.1} kN", f.pull / 1e3)),
            judged(
                format!("{:.0} % of them cavitates, air is down {:.0} %", 100.0 * cavitates, 100.0 * aired),
                cavitates + aired < 0.05,
            ),
        ];
        return (title, lines);
    }
    let mut lines = vec![
        plain(format!(
            "speed {:.1} m/s, trim {:.2} degrees, wetted length {:.2} beams",
            r.speed,
            r.trim.to_degrees(),
            r.wetted
        )),
        plain(format!("water: {}", if rig.waves { "0.4 m waves from ahead" } else { "calm" })),
    ];
    if let Some(e) = r.steady {
        lines.push(plain(format!(
            "Savitsky on calm water: trim {:.2} degrees, wetted {:.2}, resistance {:.2} kN",
            e.trim.to_degrees(),
            e.wetted,
            e.resistance.value() / 1e3
        )));
    }
    lines.push(judged(format!("hardest slam {:.0} kPa (Wagner)", r.slam / 1e3), r.slam < 1e5));
    (title, lines)
}

/// Bench 3's wake basin.
fn wakes(rig: &Wakes) -> (String, Vec<Line>) {
    let title = "Bench 3, wake basin: a workboat at 5 m/s, 12 m off one lying still (Enter: again)".to_owned();
    let Some(r) = rig.rocked() else { return (title, Vec::new()) };
    let [pitch, heel] = r.attitude.map(f64::to_degrees);
    (
        title,
        vec![
            plain(format!(
                "the runner is {:.0} m {}",
                r.past.abs(),
                if r.past < 0.0 { "short of it" } else { "past it" }
            )),
            plain(format!("wake at the still boat {:.0} mm, heave {:.0} mm", 1e3 * r.rise, 1e3 * r.heave)),
            plain(format!("pitch {pitch:.2}, heel {heel:.2}, most heel {:.2} degrees", rig.most_heel.to_degrees())),
        ],
    )
}

/// Bench 4's screw stand.
fn screw(rig: &ScrewStand) -> (String, Vec<Line>) {
    let how = match rig.running {
        Running::Clean => "clean",
        Running::Cavitating => "cavitating",
        Running::Ventilating => "drawing air",
        Running::Bollard => "in still water",
        Running::Stopping => "turned astern in the stream, stopping a ship",
        Running::Held => "held still in the stream",
    };
    let (depth, revs, stream) = rig.running.setting();
    let r = rig.reading();
    let [washed, bare] = r.rudder;
    (
        format!("Bench 4, a 0.6 m B-series screw: {how} (Enter: next)"),
        vec![
            plain(format!("shaft {depth:.1} m down at {revs:.0} rev/s, stream {stream:.0} m/s")),
            plain(format!(
                "thrust {:.2} kN, torque {:.0} N m, J {:.2}, efficiency {:.0} %",
                r.loads.thrust.value() / 1e3,
                r.loads.torque.value(),
                r.loads.advance,
                100.0 * r.efficiency
            )),
            judged(
                format!("back cavitation {:.0} %, thrust kept {:.0} %", r.loads.cavitation, 100.0 * r.loads.kept),
                r.loads.kept > 0.99,
            ),
            plain(format!("wash {:.1} m/s; the rudder at 20 degrees pushes {:.2} kN", r.wash, washed / 1e3)),
            plain(format!("without the screw it would push {:.2} kN", bare / 1e3)),
        ],
    )
}

/// Bench 4's jet boat.
fn jet(rig: &JetBoat) -> (String, Vec<Line>) {
    let title = "Bench 4, an 8 t boat on a waterjet (Enter drops and lifts the bucket)".to_owned();
    let Some(r) = rig.underway() else { return (title, Vec::new()) };
    (
        title,
        vec![
            plain(format!("bucket {:.0} degrees down", r.bucket.to_degrees())),
            plain(format!("jet {:.1} kN {}", r.thrust.abs() / 1e3, if r.thrust < 0.0 { "astern" } else { "ahead" })),
            plain(format!("speed {:.2} m/s {}", r.speed.abs(), if r.speed < 0.0 { "astern" } else { "ahead" })),
            plain(format!(
                "pump {:.0} rpm, {:.2} m3/s, {:.0} kW",
                r.shaft * 60.0 / core::f64::consts::TAU,
                r.pump.flow.value(),
                r.shaft * r.pump.torque.value() / 1e3
            )),
            judged(format!("suction {:.0} % of what it needs", 100.0 * r.pump.margin.min(9.99)), r.pump.margin >= 1.0),
        ],
    )
}

/// Bench 2's aeroplane.
fn airstrip(rig: &Airstrip) -> (String, Vec<Line>) {
    let how = match rig.arrival {
        Arrival::Sound => "lands",
        Arrival::Worn => "lands with its nosewheel's shimmy damper worn out",
        Arrival::Folds => "lands on a nose leg that folds",
        Arrival::Dropped => "is dropped on the runway at 6 m/s",
        Arrival::Cut => "lands with its elevator's up cable parted",
        Arrival::Cold => "lands at -40 C, its control cables loose",
    };
    let title = format!("Bench 2, a light aeroplane {how} (Enter: the next)");
    let Some(r) = rig.rolling() else { return (title, Vec::new()) };
    let [now, most] = r.wheel.map(f64::to_degrees);
    let (blows, twist, parted) = r.struck;
    let (angle, [up, down]) = r.elevator;
    let mut lines = vec![
        plain(format!(
            "{:.1} m/s, wheels {:.1} m up, nose {:+.1} degrees",
            r.speed,
            r.height.max(0.0),
            r.nose.to_degrees()
        )),
        plain(format!("nosewheel carries {:.0} N", r.load)),
        judged(format!("nosewheel {now:+.1} degrees, {most:.1} at most"), most < 3.0),
        plain(format!("propeller {:.0} rev/min", r.propeller * 9.549_3)),
        plain(format!("elevator {:+.1} degrees, its cables pull {up:.0} N up, {down:.0} N down", angle.to_degrees())),
    ];
    let [port, starboard] = r.bent.map(|b| 100.0 * b);
    if port.max(starboard) > 0.0 {
        lines.push(judged(format!("its main legs are bent {port:.0} and {starboard:.0} cm for good"), false));
    }
    if blows > 0 {
        lines.push(judged(
            format!("{blows} blows on the runway, the crank twisted to {:.0} % of what parts it", 100.0 * twist),
            !parted,
        ));
    }
    (title, lines)
}

/// Bench 2's aeroplane on floats.
fn floats(rig: &FloatPlane) -> (String, Vec<Line>) {
    let title = "Bench 2, a light aeroplane on floats (Enter: down onto the water, and off it again)".to_owned();
    let Some(s) = rig.skimming() else { return (title, Vec::new()) };
    let how = if s.floats < 0.01 {
        "it flies"
    } else if s.planes > 0.5 {
        "it is up on its step"
    } else {
        "it floats"
    };
    let lines = vec![
        plain(format!("{:.1} m/s, nose {:+.1} degrees: {how}", s.speed, s.nose.to_degrees())),
        plain(format!("its floats' step is {:+.2} m over the water", s.keel)),
        plain(format!("they carry {:.0} % of it, {:.0} % of that by planing", 100.0 * s.floats, 100.0 * s.planes)),
        plain(format!("propeller {:.0} rev/min", s.propeller * 9.549_3)),
    ];
    (title, lines)
}

/// Bench 2's aeroplane in a dive.
fn dive(rig: &Dive) -> (String, Vec<Line>) {
    let wing = match rig.wing {
        DiveWing::Sound => "its wing sound",
        DiveWing::Loose => "the skin round its spar loose",
        DiveWing::Wet => "its wing's skin loose and rain water in it",
    };
    let title = format!("Bench 2, a light aeroplane in a dive, {wing} (Enter: the next)");
    let Some(d) = rig.diving() else { return (title, Vec::new()) };
    let tip = |side: &str, off: bool, (rise, twist): (f64, f64)| {
        if off {
            return judged(format!("{side} half of its wing: OFF"), false);
        }
        judged(
            format!("{side} tip {:+.0} mm up, twisted {:+.2} degrees", 1e3 * rise, twist.to_degrees()),
            twist.abs() < 0.03 && rise.abs() < 0.3,
        )
    };
    let ([right, left], [right_off, left_off]) = (d.tips, d.off);
    let lines = vec![
        plain(format!("{:.1} m/s, {:.0} m up", d.speed, d.height.max(0.0))),
        tip("right", right_off, right),
        tip("left", left_off, left),
        judged(format!("it swings {:.2} degrees from side to side", d.swings.to_degrees()), d.swings < 0.01),
    ];
    (title, lines)
}

/// Bench 2's helicopter on its legs.
fn runup(rig: &RunUp) -> (String, Vec<Line>) {
    let dampers = if rig.worn { "worn out" } else { "sound" };
    let title =
        format!("Bench 2, a helicopter run up on its legs, its blades' lag dampers {dampers} (Enter: the other)");
    let Some(s) = rig.shaking() else { return (title, Vec::new()) };
    let mut lines = vec![
        plain(format!("rotor at {:.0} % of its speed", 100.0 * s.rotor)),
        judged(
            format!(
                "a blade is {:.1} degrees out of place, their middle {:.0} mm off the shaft",
                s.lag.to_degrees(),
                1e3 * s.off
            ),
            s.off < 0.02,
        ),
        judged(format!("its mast sways {:.0} mm to either side", 1e3 * s.sways), s.sways < 0.05),
        plain(format!("it leans {:.1} degrees", s.leans.to_degrees())),
    ];
    if s.struck > 0 {
        lines.push(judged(format!("{} lengths of blade broken off, the engine cut", s.struck), false));
    }
    (title, lines)
}

/// Bench 2's aeroplane in cloud.
fn blind(rig: &BlindFlight) -> (String, Vec<Line>) {
    let how = match rig.scan {
        Scan::Sound => "its instruments' vacuum pump sound",
        Scan::Trusts => "its vacuum pump dead for 11 minutes, its pilot on the horizon",
        Scan::Checks => "its vacuum pump dead for 11 minutes, its pilot on the turn needle",
    };
    let title = format!("Bench 2, an aeroplane in cloud, {how} (Enter: the next)");
    let r = rig.reading();
    let deg = f64::to_degrees;
    let [nose, shows] = r.nose.map(deg);
    let [heading, gyro, compass] = r.heading.map(deg);
    let lines = vec![
        judged(
            format!("vacuum {:.1} kPa, the horizon's wheel {:.0} rev/min", 1e-3 * r.suction, r.wheel),
            r.suction > 0.0,
        ),
        judged(format!("banked {:+.0} degrees", deg(r.bank[0])), r.bank[0].abs() < 0.1),
        judged(format!("the horizon shows {:+.0} degrees", deg(r.bank[1])), (r.bank[0] - r.bank[1]).abs() < 0.1),
        plain(format!("nose {nose:+.0} degrees, shown {shows:+.0}")),
        plain(format!("heading {heading:03.0}, the gyro shows {gyro:03.0}, the compass {compass:03.0}")),
        plain(format!("turn needle {:+.1} marks, ball {:+.0} degrees", r.needle.0, deg(r.needle.1))),
        plain(format!("{:.0} m/s, {:.0} m high, {:.1} g", r.speed, r.height, r.load)),
        judged(
            format!("gone round {:+.0} degrees{}", deg(r.round), if r.down { ", FLOWN INTO THE GROUND" } else { "" }),
            !r.down,
        ),
    ];
    (title, lines)
}

/// Bench 3's boat on its stern drive.
fn drive(rig: &SternDrive) -> (String, Vec<Line>) {
    let does = match rig.does {
        Does::Tucked => "sets off with its leg tucked in",
        Does::Trimmed => "with its leg trimmed out",
        Does::Lifted => "with its leg out too far",
        Does::Strikes => "meets a boulder",
        Does::Slams => "stops, revs, and is thrown into gear",
    };
    let title = format!("Bench 3, a 3 t boat on a stern drive {does} (Enter: the next)");
    let Some(d) = rig.driven() else { return (title, Vec::new()) };
    let [engine, screw] = d.turning.map(|w| w * 9.549_3);
    let lines = vec![
        plain(format!(
            "{:.1} m/s, bow up {:.1} degrees, leg {:+.0} degrees out",
            d.speed,
            d.trim.to_degrees(),
            d.leg.to_degrees()
        )),
        plain(format!("engine {engine:.0} rev/min, {:?}, screw {screw:.0}", rig.leg.gear)),
        judged(
            format!("thrust {:.1} kN, {:.0} % of it kept near the surface", 1e-3 * d.thrust, 100.0 * d.kept),
            d.kept > 0.8,
        ),
        judged(
            format!("{:.0} N m through its hub, {:.0} % of its grip left", d.torque, 100.0 * rig.leg.grip),
            rig.leg.grip > 0.95,
        ),
        judged(
            format!("skeg {}, screw struck {} times", if rig.skeg { "on" } else { "gone" }, rig.struck),
            rig.skeg && rig.struck == 0,
        ),
    ];
    (title, lines)
}

/// Bench 4's boat at a quay.
fn alongside(rig: &Alongside) -> (String, Vec<Line>) {
    let how = match rig.berthing {
        Berthing::Gently => "comes alongside as she should",
        Berthing::Passed => "is made fast as a ship goes by",
        Berthing::Slack => "is made fast on lines left slack as a ship goes by",
        Berthing::Fast => "comes alongside too fast",
    };
    let title = format!("Bench 4, an 8 t boat {how} (Enter: the next)");
    let Some(b) = rig.lies() else { return (title, Vec::new()) };
    let [off, closes] = b.off;
    let [aft, middle, fore] = b.squeezed.map(|s| 100.0 * s);
    let mut lines = vec![
        plain(format!("{off:.2} m off the quay, closing at {closes:.2} m/s")),
        plain(format!("fenders squeezed {aft:.0}, {middle:.0} and {fore:.0} cm of 20")),
        judged(format!("her side has struck the quay with {:.0} kN", 1e-3 * b.struck), b.struck <= 0.0),
    ];
    if matches!(rig.berthing, Berthing::Passed | Berthing::Slack) {
        lines.push(plain(format!("surged {:+.2} m along it", b.surged)));
        for (name, ([pull, most], state)) in ["bow", "stern"].into_iter().zip(b.lines) {
            let (is, sound) = match state {
                Held::Whole => (format!("pulls {:.1} kN, {:.1} at most", 1e-3 * pull, 1e-3 * most), true),
                Held::Parted => ("has parted".to_owned(), false),
                Held::TornOut => ("has torn its cleat out of her deck".to_owned(), false),
            };
            lines.push(judged(format!("{name} line {is}"), sound));
        }
    }
    (title, lines)
}

/// Bench 4's boat cooled by the sea.
fn seawater(rig: &SeaWater) -> (String, Vec<Line>) {
    let trouble = match rig.trouble {
        Trouble::Sound => "",
        Trouble::Nipped => ", her shaft's gland nipped up dry",
        Trouble::Slack => ", her shaft's gland backed off",
        Trouble::Bagged => ", a bag over her strainer",
        Trouble::Shut => ", her seacock shut",
        Trouble::Opened => ", her seacock opened again",
        Trouble::Parted => ", her brass fitting broken off after a thousand days",
    };
    let title = format!("Bench 4, an 8 t boat cooled by the sea{trouble} (Enter: the next)");
    let Some(c) = rig.cooled() else { return (title, Vec::new()) };
    let ([block, coolant], (rubber, vanes), [water, out]) = (c.block, c.rubber, c.bilge);
    let lines = vec![
        plain(format!("{:.1} m/s, engine {:.0} rev/min", c.speed, c.engine * 9.549_3)),
        judged(format!("block {block:.0} C, coolant {coolant:.0} C"), block < 110.0),
        plain(format!("sea water {:.2} kg/s through its exchanger", c.flow)),
        judged(
            format!(
                "her shaft's gland drips {:.0} times a minute, {:.0} C, its shaft scored {:.2} mm",
                c.gland[0], c.gland[1], c.gland[2]
            ),
            (1.0..60.0).contains(&c.gland[0]) && c.gland[1] < 60.0,
        ),
        judged(format!("its pump's rubber {rubber:.0} C, {:.0} % of its vanes left", 100.0 * vanes), vanes > 0.99),
        judged(format!("{:.0} L in her, bilge pump {:.1} L/s", 1e3 * water, 1e3 * out), water < 0.05),
    ];
    (title, lines)
}

/// Bench 3's boat on the sand.
fn aground(rig: &Aground) -> (String, Vec<Line>) {
    let title = "Bench 3, an 8 t boat on a beach as the tide goes out (Enter turns the tide)".to_owned();
    let Some(l) = rig.lying() else { return (title, Vec::new()) };
    let lines = vec![
        plain(format!("tide {:+.2} m, {:.2} m of water under her middle", l.tide, l.depth.max(0.0))),
        judged(format!("the sand bears {:.0} % of her weight", 100.0 * l.bears), l.bears <= 0.0),
        plain(format!("heels {:.1} degrees, bows {:+.1} degrees", l.heel.to_degrees(), l.trim.to_degrees())),
    ];
    (title, lines)
}

/// Bench 3's slipway.
fn slipway(rig: &Slipway) -> (String, Vec<Line>) {
    let title = "Bench 3, an 8 t boat in a cradle on a slip of 1 in 8 (Enter: let her down, haul her out)".to_owned();
    let Some(s) = rig.slipping() else { return (title, Vec::new()) };
    let lines = vec![
        plain(format!("cradle {:.1} m {} the waterline", s.up.abs(), if s.up < 0.0 { "below" } else { "above" })),
        plain(format!("winch pulls {:.1} kN", s.pull / 1e3)),
        plain(format!("the water carries {:.0} % of her", 100.0 * s.floats)),
        judged(
            if s.clear > 0.02 {
                format!("afloat, {:.2} m over her blocks", s.clear)
            } else {
                "on her blocks".to_owned()
            },
            s.clear > 0.02,
        ),
        plain(format!("heels {:.1} degrees", s.heel.to_degrees())),
    ];
    (title, lines)
}

/// Bench 4's barges.
fn barges(rig: &Twins) -> (String, Vec<Line>) {
    let names = ["undivided", "five rooms and a 60 m3/h pump", "undivided, cargo low, hatches shut"];
    let lines = rig.afloat().into_iter().zip(names).filter_map(|(a, name)| {
        let a = a?;
        let state = if a.over() { "CAPSIZED" } else { "afloat" };
        Some(judged(
            format!("{name}: {state}, heel {:.1} degrees, {:.1} m3 aboard", a.heel.to_degrees().abs(), a.water),
            !a.over(),
        ))
    });
    let mut out = vec![plain(format!("{:.0} s since the hole, {HURRY:.0} times real time", rig.elapsed()))];
    out.extend(lines);
    if let Some((flow, charge)) = rig.barges.iter().flatten().find_map(kn_stress::air_water::Barge::bilge) {
        out.push(plain(format!("bilge pump {:.1} L/s, battery {:.0} % charged", flow * 1e3, 100.0 * charge)));
    }
    ("Bench 4, three 40 t barges with a 10 cm hole in the bottom (Enter opens the shut one's hatches)".to_owned(), out)
}

/// Bench 4's boats at anchor.
fn anchorage(rig: &Anchorage) -> (String, Vec<Line>) {
    let title =
        format!("Bench 4, two 8 t boats at anchor in 8 m, {:.0} m/s of wind (Enter: pay out chain)", rig.wind());
    let lines = rig.lies().map(|l| {
        let ([out, dragged], h) = (l.out, l.holds);
        let does = if h.drags { "DRAGGING" } else { "held" };
        judged(
            format!(
                "{out:.0} m out, {:.0} m on the bed: {:.2} of {:.2} kN at the anchor, chain {:.0} degrees up, {does}, {dragged:.0} m so far",
                h.chain.lies.value(),
                h.pull.value() / 1e3,
                h.most.value() / 1e3,
                h.chain.lifts.value().to_degrees(),
            ),
            !h.drags,
        )
    });
    (title, lines.collect())
}

/// Bench 4's boat that weighs her anchor.
fn heaving(rig: &Heaving) -> (String, Vec<Line>) {
    let against = match rig.against {
        Against::Breeze => "in a breeze",
        Against::Gale => "in a gale",
        Against::Rock => "with her anchor under a rock",
    };
    let title = format!("Bench 4, a boat weighs her anchor {against} (Enter: the next)");
    let r = rig.reading();
    let anchor = match (r.home, r.aweigh) {
        (true, _) => "home on its roller",
        (_, true) => "AWEIGH, coming up",
        _ => "holds the bed",
    };
    let w = r.windlass;
    let lines = vec![
        plain(format!("{:.0} m/s of wind; the anchor {anchor}", r.wind)),
        plain(format!(
            "{:.1} m of chain out, it pulls {:.2} kN, her bow {:.1} degrees down",
            r.out,
            1e-3 * r.pulls,
            r.dips.to_degrees()
        )),
        judged(
            format!(
                "the windlass brings in {:.1} m/min; its motor turns at {:.0} rev/min on {:.0} A",
                60.0 * w.comes.value(),
                w.motor.value() * 9.549_3,
                w.draws.value()
            ),
            w.draws.value() < 150.0,
        ),
        judged(
            (if r.tripped { "its breaker has TRIPPED: the stopper holds the chain" } else { "its breaker is in" })
                .to_owned(),
            !r.tripped,
        ),
        judged(format!("batteries {:.1} V", r.volts), r.volts > 11.5),
    ];
    (title, lines)
}

/// Bench 5's lines at its two bridges in a flood.
fn washout(rig: &Washout) -> (String, Vec<Line>) {
    let stream = rig.stream();
    let river = format!(
        "{:.0} h into the flood the river runs {:.1} m deep at {:.1} m/s; its bed moves from {:.1}",
        rig.hours(),
        stream.depth.value(),
        stream.speed.value(),
        stream.critical().value()
    );
    let bridge = |b: kn_stress::air_water::Stands| {
        let stands = b.gave.map_or_else(
            || {
                format!(
                    "{:.0} % of it stands on ground, pressed to {:.0} % of what that bears",
                    100.0 * b.share,
                    100.0 * b.pressed
                )
            },
            |h| {
                format!(
                    "GAVE WAY after {h:.0} h: its pier leans {:.1}\u{b0} and its road hangs {:.2} m down",
                    b.leans,
                    b.sags.value()
                )
            },
        );
        let wood = if b.wood { " and driftwood" } else { "" };
        let hole =
            format!("footing {:.1} m under the bed, a hole {:.1} m deep{wood} at it", b.base.value(), b.hole.value());
        judged(format!("{hole}: {stands}"), b.gave.is_none())
    };
    let lines = core::iter::once(plain(river)).chain(rig.bridges().into_iter().map(bridge));
    ("Bench 5, two bridges on a sand bed in a flood".to_owned(), lines.collect())
}

/// Bench 5's lines at its frozen lake.
fn frozen(rig: &Frozen) -> (String, Vec<Line>) {
    let lines = rig.crossings().into_iter().map(|c| {
        let ice = format!("{:.0} cm of ice, {} nights'", 100.0 * c.ice.value(), c.nights);
        let goes = format!("{:.0} km/h, its wave goes {:.0}", 3.6 * c.speed, 3.6 * c.wave);
        let bears = if c.floes > 0 {
            let engine = if c.running { "its engine still runs" } else { "its engine is drowned" };
            format!("BROKEN into {} floes, the truck {:.1} m down, {engine}", c.floes, (1.15 - c.at[1]).max(0.0))
        } else {
            format!("bent to {:.0} % of what breaks it, cracked {} times", 100.0 * c.asked, c.cracks)
        };
        let stands = if c.stood > 0.05 {
            let water = if c.flooded { ", the water over the ice round it" } else { "" };
            format!(", parked {:.1} h{water}", c.stood)
        } else {
            String::new()
        };
        judged(format!("{ice}: {goes}, {bears}{stands}"), c.floes == 0)
    });
    ("Bench 5, four 4x4s over a frozen lake 3 m deep, the last parked on it".to_owned(), lines.collect())
}

/// Bench 5's lines.
fn ford(rig: &Ford) -> (String, Vec<Line>) {
    let lines = rig.instruments().into_iter().map(|t| {
        let engine = if t.running { "engine running".to_owned() } else { format!("HYDROLOCKED on {:.0} cm3", t.drawn) };
        judged(
            format!(
                "{}: {:.1} m in {:.2} m of water at {:.1} m/s, {:.0} % afloat, {engine}, fan {}, {:.0} mA off its battery",
                if t.snorkel { "snorkel" } else { "stock intake" },
                t.at,
                t.depth,
                t.speed,
                100.0 * t.floating,
                if t.fan.1 { format!("{:.0} rpm", t.fan.0 * 30.0 / core::f64::consts::PI) } else { "BROKEN".to_owned() },
                1e3 * t.leak
            ),
            t.running,
        )
    });
    ("Bench 5, two 4x4s at a 1.2 m ford, the river at 1 m/s".to_owned(), lines.collect())
}
