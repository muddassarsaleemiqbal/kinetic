//! A program from its text.

use super::{DEEP, Fault, Join, Place, Program, Step};
use crate::timer::Kind;

/// Reads `text`, checking that every instruction finds the blocks it works on.
pub(super) fn program(text: &str) -> Result<Program, Fault> {
    let mut made = Program::default();
    let (mut depth, mut driven) = (0_usize, true);
    for (k, raw) in text.lines().enumerate() {
        let line = raw.split("//").next().unwrap_or("").trim();
        if line.is_empty() {
            continue;
        }
        let fault = |what: String| Fault { line: k + 1, what };
        let step = step(line, &mut made.edges).map_err(fault)?;
        let (needs, leaves) = match step {
            Step::Contact(Join::Load, ..) => (0, if driven { 1 } else { depth + 1 }),
            Step::Block(_) => (2, depth.saturating_sub(1)),
            _ => (1, depth),
        };
        let drives = !matches!(step, Step::Contact(..) | Step::Block(_) | Step::Not | Step::Edge(..));
        if depth < needs {
            return Err(fault(if needs == 1 {
                "a rung begins with LD".into()
            } else {
                "there are no two blocks to join".into()
            }));
        }
        if driven && !drives && !matches!(step, Step::Contact(Join::Load, ..)) && k > 0 {
            return Err(fault("the rung has ended: the next begins with LD".into()));
        }
        if drives && depth > 1 {
            return Err(fault("blocks are left over: join them with ANB or ORB first".into()));
        }
        if leaves > DEEP {
            return Err(fault(format!("no more than {DEEP} blocks at once")));
        }
        (depth, driven) = (leaves, drives);
        made.steps.push(step);
    }
    Ok(made)
}

fn step(line: &str, edges: &mut usize) -> Result<Step, String> {
    let mut words = line.split_whitespace();
    let name = words.next().unwrap_or("").to_ascii_uppercase();
    let (first, second) = (words.next(), words.next());
    if let Some(extra) = words.next() {
        return Err(format!("{extra} is one word too many"));
    }
    let mut edge = || {
        *edges += 1;
        *edges - 1
    };
    let place = || place(first.ok_or_else(|| format!("{name} needs a place, like I0"))?);
    let timer = |kind: Kind| match place()? {
        Place::Timer(n) => Ok(Step::Time(n, kind, seconds(second)?)),
        _ => Err(format!("{name} runs a timer, like T0")),
    };
    let (made, takes) = match name.as_str() {
        "LD" => (Step::Contact(Join::Load, place()?, false), 1),
        "LDN" => (Step::Contact(Join::Load, place()?, true), 1),
        "AND" => (Step::Contact(Join::And, place()?, false), 1),
        "ANDN" => (Step::Contact(Join::And, place()?, true), 1),
        "OR" => (Step::Contact(Join::Or, place()?, false), 1),
        "ORN" => (Step::Contact(Join::Or, place()?, true), 1),
        "XOR" => (Step::Contact(Join::Xor, place()?, false), 1),
        "ANB" => (Step::Block(Join::And), 0),
        "ORB" => (Step::Block(Join::Or), 0),
        "NOT" => (Step::Not, 0),
        "UP" => (Step::Edge(true, edge()), 0),
        "DN" => (Step::Edge(false, edge()), 0),
        "ST" => (Step::Store(coil(place()?)?, false), 1),
        "STN" => (Step::Store(coil(place()?)?, true), 1),
        "S" => (Step::Set(coil(place()?)?), 1),
        "R" => match place()? {
            Place::Input(_) => return Err("nothing resets an input".into()),
            p => (Step::Reset(p), 1),
        },
        "TON" => (timer(Kind::OnDelay)?, 2),
        "TOF" => (timer(Kind::OffDelay)?, 2),
        "TP" => (timer(Kind::Pulse)?, 2),
        "CTU" => match (place()?, second.map(str::parse)) {
            (Place::Counter(n), Some(Ok(to))) => (Step::Count(n, to, edge()), 2),
            _ => return Err("CTU needs a counter and a count, like CTU C0 10".into()),
        },
        _ => return Err(format!("{name} is no instruction")),
    };
    let given = usize::from(first.is_some()) + usize::from(second.is_some());
    if given == takes { Ok(made) } else { Err(format!("{name} takes {takes} words after it, not {given}")) }
}

/// A place that a rung may drive.
fn coil(p: Place) -> Result<Place, String> {
    match p {
        Place::Output(_) | Place::Memory(_) => Ok(p),
        _ => Err("only outputs and memory can be driven so".into()),
    }
}

fn place(word: &str) -> Result<Place, String> {
    let wrong = || format!("{word} is no place: they are like I0, Q0, M0, T0 and C0");
    let mut letters = word.chars();
    let kind = letters.next().ok_or_else(wrong)?.to_ascii_uppercase();
    let n: u8 = letters.as_str().parse().map_err(|_| wrong())?;
    let (made, most) = match kind {
        'I' => (Place::Input(n), 31),
        'Q' => (Place::Output(n), 31),
        'M' => (Place::Memory(n), 63),
        'T' => (Place::Timer(n), 63),
        'C' => (Place::Counter(n), 63),
        _ => return Err(wrong()),
    };
    if n <= most { Ok(made) } else { Err(format!("{word}: the last is {kind}{most}")) }
}

/// A time like `200ms`, `5s`, `1.5m` or `2h`.
fn seconds(word: Option<&str>) -> Result<f64, String> {
    let word = word.ok_or("a timer needs a time, like 5s")?;
    let wrong = || format!("{word} is no time: they are like 200ms, 5s, 2m and 1h");
    let at = word.find(|c: char| c.is_ascii_alphabetic()).ok_or_else(wrong)?;
    let (number, unit) = word.split_at(at);
    let scale = match unit.to_ascii_lowercase().as_str() {
        "ms" => 1e-3,
        "s" => 1.0,
        "m" => 60.0,
        "h" => 3_600.0,
        _ => return Err(wrong()),
    };
    let value: f64 = number.parse().map_err(|_| wrong())?;
    if value.is_finite() && value >= 0.0 { Ok(value * scale) } else { Err(wrong()) }
}
