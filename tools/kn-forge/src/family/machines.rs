//! Machines' scenes M1, M3, M4 and M5 (`machines.md` §5, plan 1.19): the machines' share of a frame and the whole,
//! against their budgets. The machine scenes give no hash yet, so they have no thread check.

use kn_stress::machines::scenes::{MachineKind, measure};

use super::{Family, Opts};
use crate::report::{Line, Report};

/// The machines family.
pub const FAMILY: Family = Family {
    name: "machines",
    about: "machines' scenes M1, M3, M4, M5: engines, gensets, field machines, the yard",
    scenes: || MachineKind::ALL.iter().map(|k| k.name()).collect(),
    find: |s| MachineKind::by_name(s).map(MachineKind::name),
    defaults: |_| (300, 60),
    measure: run,
    hashes: |_, _, _| Vec::new(),
    save: |_, _, _| None,
};

fn run(name: &str, o: &Opts) -> Option<Report> {
    let kind = MachineKind::by_name(name)?;
    let m = measure(kind, usize::try_from(o.scale).ok()?, o.warm, o.frames)?;
    let b = kind.budget();
    let at1 = |x: f64| (o.scale == 1).then_some(x);
    let average = match o.scale {
        1 => Some(b.machines.0),
        2 => Some(b.scaled[0]),
        4 => Some(b.scaled[1]),
        8 => Some(b.scaled[2]),
        _ => None,
    };
    let mut notes = Vec::new();
    if let Some(mb) = m.peak_mb {
        let ram = if o.scale == 1 { b.ram.0 } else { b.ram.1 };
        notes.push(("peak memory".to_owned(), format!("{mb:.0} MB (the design allows {ram:.0})")));
    }
    Some(Report {
        family: FAMILY.name,
        scene: kind.name().to_owned(),
        scale: o.scale,
        frames: o.frames,
        warm: o.warm,
        lines: vec![
            Line::time("machines average", m.machines.0, average),
            Line::time("machines worst", m.machines.1, at1(b.machines.1)),
            Line::time("whole average", m.total.0, at1(b.total.0)),
            Line::time("whole worst", m.total.1, at1(b.total.1)),
        ],
        notes,
        ..Report::default()
    })
}
