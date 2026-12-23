//! Bench 3's crawlers: which machine, on what ground, driving how; its tracks' grease let out and put back; its frame,
//! and what it shows.

use kn_stress::traction::bench::crawl::{Crawl, End, Lie, Machine, Move, Side};

use super::Act;
use crate::palette::Tone;

/// Steps a 60 fps frame.
const STEPS: u32 = 4;

/// How far a press runs its outer track on dry joints and a stuck roller, km.
const NEGLECT: f64 = 25.0;

/// What the bench is built with.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct Site {
    pub(crate) machine: Machine,
    pub(crate) lie: Lie,
    pub(crate) what: Move,
}

impl Site {
    /// The machine on its ground. `None` if it cannot be built.
    pub(super) fn build(self) -> Option<Crawl> {
        Crawl::new(self.machine, self.lie, self.what)
    }

    /// Does what a key asks of the bench or of the machine on it; returns whether it must be built again.
    pub(super) fn act(&mut self, act: Act, rig: &mut Crawl) -> bool {
        let before = *self;
        match act {
            Act::Next => {
                self.machine = match self.machine {
                    Machine::Excavator => Machine::Dozer,
                    Machine::Dozer => Machine::Tractor,
                    Machine::Tractor => Machine::Excavator,
                };
            }
            Act::Ground => {
                self.lie = match self.lie {
                    Lie::Loam => Lie::Mud,
                    Lie::Mud => Lie::Slope,
                    Lie::Slope => Lie::Loam,
                };
            }
            Act::Sweep => {
                self.what = match self.what {
                    Move::Straight => Move::Turn,
                    Move::Turn => Move::Pivot,
                    Move::Pivot => Move::Straight,
                };
            }
            Act::Puncture => rig.leak(),
            Act::Deflate => {
                let _ = rig.cut();
            }
            Act::Check => {
                let _ = rig.neglect(NEGLECT);
            }
            Act::Wear => {
                let _ = rig.refit();
            }
            _ => {}
        }
        *self != before
    }
}

/// One 60 fps frame.
pub(super) fn frame(rig: &mut Crawl) {
    (0..STEPS).for_each(|_| rig.step());
}

/// What the machine is doing.
pub(crate) fn lines(rig: &Crawl) -> Vec<(String, Tone)> {
    let (machine, lie, what, leaking) = rig.setting();
    let r = rig.reading();
    let machine = match machine {
        Machine::Excavator => "a 20 t excavator",
        Machine::Dozer => "a 40 t bulldozer",
        Machine::Tractor => "a 16 t tractor on rubber belts",
    };
    let ground = match lie {
        Lie::Loam => "firm loam",
        Lie::Mud => "ground wet to mud",
        Lie::Slope => "a 25° clay hillside",
    };
    let what = match (what, lie) {
        (Move::Straight, _) => "straight on",
        (Move::Turn, Lie::Slope) => "turning down it",
        (Move::Turn, _) => "turning",
        (Move::Pivot, _) => "turning on the spot",
    };
    let mut out = vec![
        (format!("bench 3, {machine} on {ground}, {what}"), Tone::Plain),
        (format!("{:.2} km/h, turning {:.1}° a second", 3.6 * r.speed, r.yaw.to_degrees()), Tone::Plain),
        (turning(r.moment, r.formula, lie), Tone::Plain),
        (sunk(r.sinkage, rig.belly()), if rig.belly() > 0.0 { Tone::Busy } else { Tone::Plain }),
    ];
    out.extend(["left", "right"].iter().zip(&r.sides).map(|(name, side)| track(name, side)));
    out.extend(["left", "right"].iter().zip(&r.sides).filter_map(|(name, side)| worn(name, side)));
    if leaking {
        out.push(("the outer track's grease is running out".to_owned(), Tone::Busy));
    }
    out
}

/// What the ground turns it back with, beside the closed form's where nothing pulls it aside.
fn turning(moment: f64, formula: f64, lie: Lie) -> String {
    let hand = if lie == Lie::Slope { String::new() } else { format!("; by hand {:.0}", 1e-3 * formula) };
    format!("the ground turns it back with {:.0} kN·m{hand}", 1e-3 * moment)
}

/// How deep the tracks stand, and what the belly carries.
fn sunk(depth: f64, belly: f64) -> String {
    let on = if belly > 0.0 { format!(", {:.0} kN on its belly", 1e-3 * belly) } else { String::new() };
    format!("tracks {:.0} mm deep{on}", 1e3 * depth)
}

/// What a track's running gear has worn to; none while it is new.
fn worn(name: &str, side: &Side) -> Option<(String, Tone)> {
    let [longer, hook, flat] = side.worn;
    (flat > 0.0).then(|| {
        (
            format!(
                "{name} track run on dry pins: {:.1} % longer, its sprocket's teeth hooked {:.1} mm, its front roller stuck with a flat of {:.0} mm; it drags {:.1} kN more",
                100.0 * longer,
                1e3 * hook,
                1e3 * flat,
                1e-3 * side.drag
            ),
            if longer > 0.03 { Tone::Bad } else { Tone::Busy },
        )
    })
}

/// A track's line: its thrust, its tension and sag, and the most its flanges are pushed to of what they hold.
fn track(name: &str, side: &Side) -> (String, Tone) {
    if side.snapped {
        return (format!("{name} belt snapped where it was cut: L puts on a new one"), Tone::Bad);
    }
    if let Some(end) = side.off {
        let end = if end == End::Idler { "idler" } else { "sprocket" };
        return (format!("{name} track off its {end}: L puts it back"), Tone::Bad);
    }
    if side.slips {
        return (
            format!(
                "{name} belt slips on its drum: {:.0} kN of thrust, {:.1} kN tight",
                1e-3 * side.thrust,
                1e-3 * side.tension
            ),
            Tone::Busy,
        );
    }
    let used =
        side.ends.iter().map(|e| if e.most.value() > 0.0 { (e.push / e.most).abs() } else { 0.0 }).fold(0.0, f64::max);
    (
        format!(
            "{name} track: {:.0} kN of thrust, {:.1} kN tight, {:.0} mm of sag, {:.0} % of what its flanges hold",
            1e-3 * side.thrust,
            1e-3 * side.tension,
            1e3 * side.sag,
            100.0 * used
        ),
        if used > 0.8 { Tone::Busy } else { Tone::Plain },
    )
}
