//! What each bench's instruments read, as the panel's lines: what stands on it, what its act does, and the numbers.

use bevy::prelude::Color;
use kn_stress::air_water::{
    Aground, Anchorage, Balance, Beach, Ford, Frozen, HURRY, Helipad, Inclining, JetBoat, Lane, Phase, Rigged,
    Runabout, Running, ScrewStand, Slipway, Tow, Tunnel, Twins, Wakes,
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
        Rig::Aground(rig) => aground(rig),
        Rig::Slipway(rig) => slipway(rig),
        Rig::Screw(rig) => screw(rig),
        Rig::Jet(rig) => jet(rig),
        Rig::Barges(rig) => barges(rig),
        Rig::Anchorage(rig) => anchorage(rig),
        Rig::Ford(rig) => ford(rig),
        Rig::Frozen(rig) => frozen(rig),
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
    let out = surf.crates.map(|x| format!("{x:.0}")).join(", ");
    (
        title,
        vec![
            plain(format!("waves {open:.2} m offshore, {most:.2} m at most on the beach")),
            plain(format!("break where it is {:.2} m deep, pile the water {:.2} m up", surf.breaking, surf.setup)),
            plain(format!("crates {out} m past the waterline")),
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
        judged(format!("{ice}: {goes}, {bears}"), c.floes == 0)
    });
    ("Bench 5, three 4x4s over a frozen lake 3 m deep".to_owned(), lines.collect())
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
