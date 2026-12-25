//! Many craft's notes put on the world side by side (decisions §1556).
//!
//! A thousand engines set some 25,000 rows and drives a step, one after another on one thread, each row's 440 bytes brought back from
//! the core that solved it last: an eighth of the scene's time. Which of them a craft sets are its own, and a craft's rows and joints
//! are mostly made one after another. So where each craft's lie past those of the craft before it, the lists are cut between them and
//! every craft's are set by a thread that has them to itself. What a note asks of the whole world (a tree woken, an edit counted) is
//! written down and done after.

use core::ops::Range;
use core::sync::atomic::{AtomicBool, Ordering};

use rayon::prelude::*;

use kn_articulation::{Coulomb, ExternalEntry, JointEntry, JointPlace};

use super::super::api::lay_drive;
use super::super::external::{is_live, lay_kind, lay_law, rubs, takes_cap, valid};
use super::{Note, Notes, World, next_sides};

/// The notes worth a second thread's while.
const NOTES: usize = 2048;
/// The trees one task wakes, at least.
const TREES: usize = 1024;

/// The rows and the joints one craft's notes are about: from the first of each to past the last.
#[derive(Clone, Debug)]
struct Span {
    rows: Range<usize>,
    joints: Range<usize>,
}

/// What one craft's notes ask of the whole world.
#[derive(Default)]
struct Asked {
    refused: u64,
    /// Whether a row or a drive is of another sort now ([`kn_constraint::Roster`]).
    sorts: bool,
    /// Whether a drive was set.
    drives: bool,
    /// How many rows were tied to another they were not tied to.
    tied: u64,
    /// The rows along a line that were set: how long it is is read again.
    lines: Vec<usize>,
    /// The notes about other things than rows and joints, in their order.
    rest: Vec<Note>,
}

impl World {
    /// [`World::take`] of each of `all` in turn, and the same to the bit; side by side where they are many and each one's rows and
    /// joints come after those of the one before.
    pub fn take_all(&mut self, all: Vec<Notes>) {
        let many = all.iter().map(|n| n.notes.len()).sum::<usize>() >= NOTES;
        let spans = if many { self.spans(&all) } else { None };
        match spans {
            Some(spans) => self.take_together(all, &spans),
            None => all.into_iter().for_each(|notes| self.take(notes)),
        }
    }

    /// Each one's span; none where two cross.
    fn spans(&self, all: &[Notes]) -> Option<Vec<Span>> {
        let mut spans: Vec<Span> = all.par_iter().map(|notes| self.span_of(notes)).collect();
        // One with none of them has its place where the one before it ends.
        let (mut row, mut joint) = (0, 0);
        for s in &mut spans {
            for (range, end) in [(&mut s.rows, &mut row), (&mut s.joints, &mut joint)] {
                if range.start >= range.end {
                    *range = *end..*end;
                } else if range.start < *end {
                    return None;
                }
                *end = range.end;
            }
        }
        (row <= self.externals.len() && joint <= self.joints.len()).then_some(spans)
    }

    fn span_of(&self, notes: &Notes) -> Span {
        // None yet.
        let empty = Range { start: usize::MAX, end: 0 };
        let mut span = Span { rows: empty.clone(), joints: empty };
        let widen = |range: &mut Range<usize>, at: usize| {
            // One not in this world is refused by whoever has the notes.
            if at != usize::MAX {
                *range = range.start.min(at)..range.end.max(at + 1);
            }
        };
        for note in &notes.notes {
            match *note {
                Note::Row(row, _) | Note::Sides(row, _) => widen(&mut span.rows, self.row_at(row)),
                Note::Friction(rows, ..) => rows.iter().for_each(|&row| widen(&mut span.rows, self.row_at(row))),
                Note::Drive(joint, _) => widen(&mut span.joints, self.joint_at(joint)),
                _ => {}
            }
        }
        span
    }

    /// Puts all of `all` on, each one's rows and joints within its own of `spans`, which follow one another.
    fn take_together(&mut self, all: Vec<Notes>, spans: &[Span]) {
        let woken: Vec<AtomicBool> = self.trees.iter().map(|_| AtomicBool::new(false)).collect();
        let wake = |tree: usize| {
            if let Some(w) = woken.get(tree) {
                w.store(true, Ordering::Relaxed);
            }
        };
        let mut externals = core::mem::take(&mut self.externals);
        let world: &Self = self;
        let shares = cut(&mut externals, spans.iter().map(|s| &s.rows));
        let (mut asked, left): (Vec<Asked>, Vec<Vec<Note>>) = all
            .into_par_iter()
            .zip(spans)
            .zip(shares)
            .map(|((notes, span), rows)| world.lay_rows(notes, (span.rows.start, rows), &wake))
            .unzip();
        self.externals = externals;
        let mut joints = core::mem::take(&mut self.joints);
        let world: &Self = self;
        let shares = cut(&mut joints, spans.iter().map(|s| &s.joints));
        asked.par_iter_mut().zip(left).zip(spans).zip(shares).for_each(|(((asked, notes), span), joints)| {
            world.lay_drives(notes, (span.joints.start, joints), asked, &wake);
        });
        self.joints = joints;
        self.trees.par_iter_mut().with_min_len(TREES).zip(&woken).for_each(|(t, woken)| {
            if woken.load(Ordering::Relaxed) {
                (t.asleep, t.still_time, t.poked) = (false, 0.0, true);
            }
        });
        for asked in asked {
            self.grant(asked);
        }
    }

    /// Lays the rows of one craft's notes, `rows` those from index `first` on; what it asks of the world, and its other notes.
    fn lay_rows(
        &self,
        notes: Notes,
        (first, rows): (usize, &mut [ExternalEntry]),
        wake: &impl Fn(usize),
    ) -> (Asked, Vec<Note>) {
        let (mut asked, mut left) = (Asked::default(), Vec::new());
        let mut noted = notes.sides.into_iter();
        for note in notes.notes {
            let (row, fine) = match note {
                Note::Row(row, _) | Note::Sides(row, _) | Note::Friction([row, _], ..) => (self.row_at(row), true),
                _ => (usize::MAX, false),
            };
            if !fine {
                left.push(note);
                continue;
            }
            let at = row.checked_sub(first).unwrap_or(usize::MAX);
            let changed = match note {
                Note::Row(_, kind) => match rows.get_mut(at).filter(|e| is_live(e) && valid(kind)) {
                    Some(e) => lay_kind(e, kind).is_some_and(|was| {
                        asked.sorts |= kn_constraint::Roster::other_sort(was, kind);
                        true
                    }),
                    None => asked.refuse(),
                },
                Note::Sides(_, count) => match count.map(|count| next_sides(count, &mut noted)) {
                    Some(sides) => rows.get_mut(at).is_some_and(|e| {
                        (e.sides, e.moved) = (sides, 0.0);
                        true
                    }),
                    None => asked.refuse(),
                },
                Note::Friction([_, normal], mu, cohesion) => {
                    let normal = self.row_at(normal);
                    let live = normal != row
                        && normal.checked_sub(first).and_then(|i| rows.get(i)).is_some_and(is_live)
                        && rubs(mu, cohesion);
                    match rows.get_mut(at).filter(|e| live && is_live(e) && takes_cap(e.kind)) {
                        Some(e) => {
                            let law = Coulomb { normal, mu, cohesion: cohesion.value() };
                            let (changed, tied) = lay_law(e, law);
                            asked.tied += u64::from(tied);
                            changed
                        }
                        None => asked.refuse(),
                    }
                }
                _ => false,
            };
            if let Some(e) = rows.get(at).filter(|_| changed) {
                if e.line.is_some() && !matches!(note, Note::Friction(..)) {
                    asked.lines.push(row);
                }
                e.sides.iter().flatten().filter_map(|&side| self.tree_under(side)).for_each(wake);
            }
        }
        (asked, left)
    }

    /// Lays the drives of one craft's `notes`, `joints` those from index `first` on: of plain joints, in a tree and not locked. The
    /// rest of the notes are left to be put on after.
    fn lay_drives(
        &self,
        notes: Vec<Note>,
        (first, joints): (usize, &mut [JointEntry]),
        asked: &mut Asked,
        wake: &impl Fn(usize),
    ) {
        for note in notes {
            let plain = match note {
                Note::Drive(joint, drive) => {
                    let ji = self.joint_at(joint);
                    let j = ji.checked_sub(first).and_then(|i| joints.get_mut(i));
                    j.filter(|j| matches!(j.place, JointPlace::Tree { .. }) && !self.locks.contains_key(&ji))
                        .map(|j| (j, drive))
                }
                _ => None,
            };
            let Some((j, drive)) = plain else {
                asked.rest.push(note);
                continue;
            };
            let Some((was, finite)) = lay_drive(j, j.desc.kind, drive) else { continue };
            asked.drives = true;
            asked.sorts |= kn_constraint::Roster::other_drive(was, (j.drive, j.drive_damping));
            asked.refused += u64::from(!finite);
            [j.parent, j.child].into_iter().filter_map(|b| self.tree_of(b)).for_each(wake);
        }
    }

    /// Does what one craft's notes asked of the whole world.
    fn grant(&mut self, asked: Asked) {
        self.refused += asked.refused;
        self.edits += asked.tied;
        self.active.tie_edits += asked.tied;
        if asked.sorts {
            self.lone.roster.other();
        }
        if asked.drives {
            self.lone.resident = false;
        }
        asked.lines.into_iter().for_each(|row| self.measure_line(row));
        asked.rest.into_iter().for_each(|note| self.put_on(note, &mut core::iter::empty()));
    }
}

impl Asked {
    /// Counts a note refused; it changes nothing.
    const fn refuse(&mut self) -> bool {
        self.refused += 1;
        false
    }
}

/// `list` cut into the parts `spans` name, which follow one another within it.
fn cut<'a, 'l, T>(mut list: &'l mut [T], spans: impl Iterator<Item = &'a Range<usize>>) -> Vec<&'l mut [T]> {
    let mut at = 0;
    spans
        .map(|span| {
            let rest = core::mem::take(&mut list);
            let (_, rest) = rest.split_at_mut_checked(span.start - at).unwrap_or_default();
            let (part, rest) = rest.split_at_mut_checked(span.len()).unwrap_or_default();
            (list, at) = (rest, span.end);
            part
        })
        .collect()
}
