//! Bench 2's helicopter.

use kn_stress::air_water::{Heats, Helipad, Iced, Lane, Phase};

use super::{Line, judged, plain};

/// Bench 2's lines.
pub(super) fn helipad(rig: &Helipad) -> (String, Vec<Line>) {
    let title = match rig.lane {
        Lane::Hover => "hover (Enter: near the ground, up again)",
        Lane::Descent => "straight down into its own wake (Enter: fly out, sink again)",
        Lane::EngineOut => "cruise at 150 m (Enter stops the engine)",
        Lane::PushOver => "cruise at 150 m (Enter pushes the nose over until the blades hit the mast)",
        Lane::Post => "hover short of a post (Enter flies its blades into it)",
        Lane::Icing => "cruise in a cloud at -15 C (Enter: the blades' heaters on; on without the generator; off)",
        Lane::Deck => "over a barge in a 1.5 m swell (Enter lands on her deck, lifts off again)",
        Lane::Dusty => "hover over a dry field (Enter: up out of the dust, down again)",
        Lane::Snow => "hover over loose snow (Enter: up out of what it blows up, down again)",
        Lane::Spray => "hover over open water (Enter: up out of its spray, down again)",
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
    if let Some(Iced { on, thrown, pull, heats, bus: [volts, amps, charge] }) = i.ice {
        let heaters = match heats {
            Heats::Off => "off",
            Heats::On => "on",
            Heats::Battery => "on, the generator's drive sheared",
        };
        lines.push(plain(format!("ice on the blades {on:.1} kg, thrown off {thrown:.1} kg, heaters {heaters}")));
        let bus = format!("bus {volts:.1} V, generator {amps:.0} A, battery {:.0} % charged", 100.0 * charge);
        lines.push(judged(bus, volts > 24.0));
        lines.push(judged(format!("sideways pull on the hub {pull:.0} N"), pull < 250.0));
    }
    if let Some([seen, breathed]) = rig.browned(30.0) {
        let it = match rig.lane {
            Lane::Snow => "snow",
            Lane::Spray => "spray",
            _ => "dust",
        };
        let what = format!("sees {:.0} % of the ground 30 m ahead, breathes {breathed:.2} g/m3 of {it}", 100.0 * seen);
        lines.push(judged(what, seen > 0.02));
        if let (Lane::Spray, Some(at)) = (rig.lane, rig.place()) {
            let level = |off: f64| rig.sea(at.x + off, at.z).unwrap_or(0.0);
            let under = [0.5, 1.0, 1.5, 2.0, 2.5, 3.0].map(level).into_iter().fold(level(0.0), f64::min);
            lines.push(plain(format!("its wash presses the water down by {:.1} mm", 1e3 * (level(60.0) - under))));
        }
    }
    (title, lines)
}
