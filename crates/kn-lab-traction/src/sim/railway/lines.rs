//! What each of the ten stations is doing, in words.

use kn_rail::creep::Railhead;
use kn_rail::hotbox::State;
use kn_rail::level::Lights;
use kn_stress::traction::bench::rail::{
    Angle, Burning, Climb, Diamond, Leaves, Load, Ride, Road, Season, Shunt, Siding, Sleepers, Sunny, Sway, Tread,
    Turnout,
};

use crate::palette::Tone;

pub(super) fn sway_lines(s: &Sway) -> Vec<(String, Tone)> {
    let r = s.reading();
    let (asked, tread) = s.setting();
    let tread = match tread {
        Tread::New => "new 1:40",
        Tread::Hollow => "worn 1:10",
        Tread::Wearing => "S1002",
    };
    let m = |x: Option<f64>| x.map_or_else(|| "no".to_owned(), |x| format!("{x:.1} m"));
    let state = if r.derailed {
        ("derailed, running on the sleepers", Tone::Bad)
    } else if r.flanging {
        ("a flange strikes its rail", Tone::Busy)
    } else {
        ("on its treads", Tone::Good)
    };
    let mut out = vec![
        (format!("bench 5, a lone wheelset, 5 t on it, at {:.0} km/h on {tread} treads", asked * 3.6), Tone::Plain),
        (format!("{:+.1} mm off the centre, swinging {:.1} mm", r.shift * 1e3, r.swing * 1e3), Tone::Plain),
        (format!("{} wavelength, Klingel's {}", m(r.wave), m(r.klingel)), Tone::Plain),
        (state.0.to_owned(), state.1),
    ];
    if let Some(w) = r.wear {
        let cut = if w.turned > 0.0 { format!(", {:.2} mm turned off", w.turned * 1e3) } else { String::new() };
        out.push((
            format!("worn {:.2} mm hollow in {:.0} km{cut}; conicity {:.3}", w.hollow * 1e3, w.run / 1e3, r.conicity),
            Tone::Plain,
        ));
    }
    out
}

pub(super) fn leaves_lines(s: &Leaves) -> Vec<(String, Tone)> {
    let r = s.reading();
    let head = match r.head {
        Railhead::Leaves => "crushed leaves",
        Railhead::Sanded => "sand",
        Railhead::Wet => "wet steel",
        _ => "dry steel",
    };
    let sand = if r.sanding { "sanding" } else { "no sand" };
    let spin = if r.slip > 1.0 { Tone::Bad } else { Tone::Good };
    vec![
        (format!("bench 5, a locomotive and four wagons at {:.0} km/h", r.speed * 3.6), Tone::Plain),
        (format!("{:.0} m along, on {head}, {sand}", r.along), Tone::Plain),
        (
            format!(
                "under it {:.0} % wet, {:.0} % leaves, {:.0} % sand",
                r.film.water * 100.0,
                r.film.leaves * 100.0,
                r.film.sand * 100.0
            ),
            Tone::Plain,
        ),
        (
            format!("notch {}: {:.0} kN at the motors, {:.0} kN on the rail", s.notch(), r.asked / 1e3, r.got / 1e3),
            Tone::Plain,
        ),
        (format!("adhesion used {:.3} of the locomotive's weight", r.adhesion), Tone::Plain),
        (format!("fastest wheel's rim {:.1} m/s over the train", r.slip), spin),
    ]
}

pub(super) fn climb_lines(s: &Climb) -> Vec<(String, Tone)> {
    let r = s.reading();
    let face = if r.greased { "greased" } else { "dry" };
    let mut out = vec![
        (
            format!("bench 5, a wagon's leading wheelset, 21 t on it, round 150 m at {:.0} km/h", r.speed * 3.6),
            Tone::Plain,
        ),
        (format!("pushed outward {:.0} kN, {:.1} mrad across the rails", r.push / 1e3, r.attack * 1e3), Tone::Plain),
    ];
    if r.derailed {
        out.push(("climbed its flange: derailed, on the sleepers".to_owned(), Tone::Bad));
        return out;
    }
    let (y, q) = r.wheel;
    let tone = if r.mean > r.nadal { Tone::Bad } else { Tone::Good };
    out.push((format!("outer wheel: {:.0} kN across, {:.0} kN down", y / 1e3, q / 1e3), Tone::Plain));
    out.push((format!("Y/Q {:.2} over 2 m, Nadal's limit {:.2} on a {face} flange", r.mean, r.nadal), tone));
    out
}

pub(super) fn turnout_lines(s: &Turnout) -> Vec<(String, Tone)> {
    let r = s.reading();
    let [straight, aside] = r.routes;
    let blades = if r.diverging { "diverging" } else { "straight" };
    let checks = if r.checked { "its frog's check rails laid" } else { "no check rails at its frog" };
    let state = if r.picked > 0 {
        (format!("a wheel took the wrong side of the nose: {} of its 4 wheelsets derailed", r.derailed), Tone::Bad)
    } else if r.derailed > 0 {
        (format!("{} of its 4 wheelsets derailed", r.derailed), Tone::Bad)
    } else if r.split() {
        ("split: its bogies are on two routes".to_owned(), Tone::Bad)
    } else {
        ("every wheelset on its rails".to_owned(), Tone::Good)
    };
    vec![
        (format!("bench 5, a wagon through a 1:9 turnout at {:.0} km/h", r.speed * 3.6), Tone::Plain),
        (
            format!("blades set {blades}, {checks}; past them {straight} wheelsets straight, {aside} diverging"),
            Tone::Plain,
        ),
        state,
    ]
}

pub(super) fn diamond_lines(s: &Diamond) -> Vec<(String, Tone)> {
    let r = s.reading();
    let angle = match s.angle() {
        Angle::Square => "at a right angle",
        Angle::Eighth => "at 1 in 8",
        Angle::Twentieth => "at 1 in 20",
    };
    let checks = if r.checked { "its check rails laid" } else { "no check rails" };
    let state = if r.derailed > 0 {
        (
            format!("{} wheels took the wrong side of a nose: {} of its 4 wheelsets derailed", r.picked, r.derailed),
            Tone::Bad,
        )
    } else {
        ("every wheelset on its rails".to_owned(), Tone::Good)
    };
    vec![
        (format!("bench 5, a wagon over a track that crosses its own {angle}, {:.0} km/h", r.speed * 3.6), Tone::Plain),
        (format!("{checks}: nothing holds a wheelset for {:.0} mm of a gap", r.alone * 1e3), Tone::Plain),
        (format!("the hardest knock {:.2} m/s", r.knock), Tone::Plain),
        state,
    ]
}

pub(super) fn siding_lines(s: &Siding) -> Vec<(String, Tone)> {
    let r = s.reading();
    let lies = match s.sleepers() {
        Sleepers::Sound => "concrete sleepers",
        Sleepers::Aged => "old timber",
        Sleepers::Loose => "old timber, its spikes loose",
        Sleepers::Rotten => "rotten timber",
    };
    let state = if r.derailed > 0 {
        (format!("a wheel has dropped between the rails: {} of its 4 wheelsets derailed", r.derailed), Tone::Bad)
    } else {
        ("every wheelset on its rails".to_owned(), Tone::Good)
    };
    let tone = if r.wide > 1e-3 { Tone::Busy } else { Tone::Plain };
    vec![
        (format!("bench 5, a full wagon of 90 t round a 150 m curve, 12 m of it on {lies}"), Tone::Plain),
        (format!("{:.0} km/h, been through {} times", r.speed.abs() * 3.6, r.passes), Tone::Plain),
        (format!("its wheels push the rails apart with {:.0} kN at most", r.push / 1e3), Tone::Plain),
        (format!("the rails stand {:.1} mm wide of their gauge at the worst", r.wide * 1e3), tone),
        state,
    ]
}

pub(super) fn weather_lines(s: &Sunny) -> Vec<(String, Tone)> {
    let r = s.reading();
    let season = match s.season() {
        Season::Mild => "a mild day",
        Season::Summer => "a summer's noon",
        Season::Heat => "a summer's noon on rails laid in winter",
        Season::Frost => "a hard frost",
        Season::Day => "a clear day in July on rails laid at 10 °C",
    };
    let than = if r.warmer < 0.0 { "colder" } else { "warmer" };
    let [now, straight] = r.push;
    let along = if straight < 0.0 { "pull" } else { "push" };
    let lies = if r.aside > 0.05 {
        (format!("the track has buckled {:.2} m aside", r.aside), Tone::Bad)
    } else {
        (format!("the track has gone {:.1} mm aside", r.aside * 1e3), Tone::Plain)
    };
    let ballast = if s.tamped() { "loose, tamped lately" } else { "settled by trains" };
    let mut out = vec![
        (format!("bench 5, a full wagon of 90 t at {:.0} km/h, {season}", r.speed.abs() * 3.6), Tone::Plain),
        (
            format!("its rails are {:.0} K {than} than they were laid, the ballast {ballast}", r.warmer.abs()),
            Tone::Plain,
        ),
        (
            format!("they {along} along with {:.0} kN of {:.0} laid straight", now.abs() / 1e3, straight.abs() / 1e3),
            Tone::Plain,
        ),
        lies,
    ];
    if let Some((hour, [air, rail])) = r.day {
        let (h, m) = (hour.floor(), (hour.fract() * 60.0).floor());
        out.push((
            format!("{h:02.0}:{m:02.0}, the air {:.0} °C and the rails {:.0} °C", air - 273.15, rail - 273.15),
            Tone::Plain,
        ));
    }
    if let Some(joint) = r.joint {
        let state =
            if joint <= 0.0 { "all shut".to_owned() } else { format!("{:.1} mm wide at the most", joint * 1e3) };
        out.push((
            format!("its 18 m rails are bolted, the joints {state}; a wheel strikes one at {:.2} m/s", r.blow),
            Tone::Plain,
        ));
    }
    if r.gap > 0.0 {
        out.push((format!("a weld has broken: the rail gapes {:.0} mm", r.gap * 1e3), Tone::Bad));
    }
    out.push(if r.derailed > 0 {
        (format!("{} of its 4 wheelsets derailed", r.derailed), Tone::Bad)
    } else {
        (format!("every wheelset on its rails, been over {} times", r.passes), Tone::Good)
    });
    out
}

pub(super) fn hot_lines(s: &Burning) -> Vec<(String, Tone)> {
    let r = s.reading();
    let state = match r.state {
        State::Sound => ("its leading left bearing is sound", Tone::Good),
        State::Failing => ("its leading left bearing has broken up, and runs on", Tone::Busy),
        State::Seized => ("the bearing has seized: the axle turns in it, steel on steel", Tone::Bad),
        State::Burnt => ("the axle's end has burnt off", Tone::Bad),
    };
    let [cup, journal] = r.warmer;
    let clock = if matches!(r.state, State::Seized | State::Burnt) { "four" } else { "sixty" };
    let mut out = vec![
        (format!("bench 5, a full wagon of 90 t at {:.0} km/h in frosty air", r.speed * 3.6), Tone::Plain),
        (state.0.to_owned(), state.1),
        (
            format!(
                "a detector by the track would read {cup:.0} K over the air; the axle's end is {journal:.0} K over it"
            ),
            Tone::Plain,
        ),
        (
            format!("the bearing takes {:.1} kW; its heat runs {clock} times as fast as the wagon", r.takes / 1e3),
            Tone::Plain,
        ),
    ];
    if r.state != State::Burnt {
        let tone = if r.near > 0.5 { Tone::Bad } else { Tone::Plain };
        out.push((
            format!("it carries {:.0} kN, {:.0} % of what the axle's end bears so hot", r.load / 1e3, r.near * 100.0),
            tone,
        ));
    } else if r.down > 0.0 {
        out.push((format!("the bogie's corner ploughs the sleepers with {:.0} kN on it", r.down / 1e3), Tone::Bad));
    }
    out.push(if r.derailed > 0 {
        (format!("{} of its 4 wheelsets derailed", r.derailed), Tone::Bad)
    } else {
        ("every wheelset on its rails".to_owned(), Tone::Good)
    });
    out
}

pub(super) fn road_lines(s: &Road) -> Vec<(String, Tone)> {
    let r = s.reading();
    let lights = match r.lights {
        Lights::Dark => ("the road is open", Tone::Good),
        Lights::Amber => ("amber: stop if you can", Tone::Busy),
        Lights::Red => ("red: stop", Tone::Bad),
    };
    let boom = |(up, off): (f64, bool)| if off { "broken off".to_owned() } else { format!("{:.0}°", up.to_degrees()) };
    let [near, far] = r.booms.map(boom);
    let (volts, charge) = r.battery;
    let (speed, off) = r.train;
    let brakes = if r.braking { ", its brakes on" } else { "" };
    let mut out = vec![
        ("bench 5, a level crossing with two half barriers".to_owned(), Tone::Plain),
        (lights.0.to_owned(), lights.1),
        (
            format!("the barriers stand at {near} and {far}, on {volts:.1} V, {:.0} % charged", charge * 100.0),
            Tone::Plain,
        ),
        (format!("a train of 405 t at {:.0} km/h, {off:.0} m off{brakes}", speed * 3.6), Tone::Plain),
        (
            format!(
                "the car at {:.0} km/h, {:.0} m {} the track",
                r.car.0 * 3.6,
                r.car.1.abs(),
                if r.car.1 < 0.0 { "before" } else { "past" }
            ),
            Tone::Plain,
        ),
    ];
    if let Some(at) = r.struck {
        out.push((format!("the train struck the car at {:.0} km/h", at * 3.6), Tone::Bad));
    }
    if r.derailed > 0 {
        out.push((format!("{} of its wheelsets derailed", r.derailed), Tone::Bad));
    }
    out
}

/// An air spring under this pressure carries nothing, Pa.
const BURST: f64 = 0.5e5;

pub(super) fn shunt_lines(s: &Shunt) -> Vec<(String, Tone)> {
    let r = s.reading();
    let control = if r.controlled { "creep control on" } else { "no creep control" };
    let brakes = if r.braked { ", brakes on" } else { "" };
    let points = match r.proved {
        Some(true) => ("points locked for the siding".to_owned(), Tone::Good),
        Some(false) => ("points locked straight on".to_owned(), Tone::Good),
        None => (format!("points {:.0} % over, their machine draws {:.1} A", r.bar * 100.0, r.draws), Tone::Busy),
    };
    let state = if r.derailed > 0 {
        (format!("{} of its and its wagon's 8 wheelsets derailed", r.derailed), Tone::Bad)
    } else if r.pushed > 0.0 {
        (format!("a stop holds it with {:.0} kN", r.pushed / 1e3), Tone::Busy)
    } else {
        ("every wheelset on its rails".to_owned(), Tone::Good)
    };
    vec![
        (format!("bench 5, a battery shunter and a loaded wagon at {:.1} km/h", r.speed * 3.6), Tone::Plain),
        (format!("asked for {:.1} km/h: {:.0} A in each motor{brakes}", r.asked * 3.6, r.amps), Tone::Plain),
        (
            format!("fastest wheel's rim {:.1} m/s over the train, {control}", r.slip),
            if r.slip > 1.0 { Tone::Bad } else { Tone::Good },
        ),
        points,
        (format!("the sliding stop pushed {:.2} m along", r.slid), Tone::Plain),
        state,
    ]
}

pub(super) fn ride_lines(s: &Ride) -> Vec<(String, Tone)> {
    let (r, asked) = (s.reading(), s.setting());
    let what = match asked.load {
        Load::Empty => "a wagon on Y25 bogies, empty, 22 t,",
        Load::Full => "a wagon on Y25 bogies, full, 90 t,",
        Load::Coach => "a coach of 45 t without yaw dampers",
        Load::Damped => "a coach of 45 t with yaw dampers",
        Load::Air => "a coach of 45 t on air springs",
    };
    let track = asked.class.map_or_else(|| "true track".to_owned(), |c| format!("class {c} track"));
    let state = if r.derailed > 0 {
        (format!("{} of its 4 wheelsets derailed", r.derailed), Tone::Bad)
    } else if r.sway > 4e-3 && asked.class.is_none() {
        ("hunting from flange to flange".to_owned(), Tone::Busy)
    } else {
        ("every wheelset on its rails".to_owned(), Tone::Good)
    };
    let [up, across] = r.shakes;
    let [least, most] = r.pressed.map(|p| p * 1e3);
    let mut out = vec![
        (format!("bench 5, {what} at {:.0} km/h over {track}", r.speed * 3.6), Tone::Plain),
        (format!("its body shakes {up:.2} m/s² up and down, {across:.2} from side to side"), Tone::Plain),
        (
            format!(
                "springs pressed {least:.0} to {most:.0} mm; lightest wheel {:.0} % of its load",
                r.lightest * 100.0
            ),
            Tone::Plain,
        ),
        state,
    ];
    let pull: f64 = s.rods().iter().sum();
    if pull.abs() > 1e3 {
        let words = if pull > 0.0 { "haul" } else { "hold" };
        out.push((
            format!("its traction rods {words} its bogies by its body with {:.0} kN", pull.abs() / 1e3),
            Tone::Plain,
        ));
    }
    if let Some((springs, main)) = r.air {
        let [front, back] = [[0, 1], [2, 3]].map(|k| k.map(|k| springs.get(k).copied().unwrap_or_default()));
        for (name, [left, right]) in [("front", front), ("rear", back)] {
            let tone = if left[0].min(right[0]) < BURST { Tone::Bad } else { Tone::Plain };
            let each =
                [left, right].map(|[bar, height]| format!("{:.1} bar at {:.0} mm", bar / 1e5, height * 1e3)).join(", ");
            out.push((format!("{name} air springs: {each}"), tone));
        }
        out.push((format!("main reservoir {:.1} bar", main / 1e5), Tone::Plain));
    }
    out
}
