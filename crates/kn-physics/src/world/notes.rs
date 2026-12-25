//! Loads noted down for the coming step and put on the world afterwards, so that many craft can work theirs out side by
//! side.
//!
//! What acts on a craft in a step (the water on its hull, the air on its skin, its screws and wheels) is worked out from
//! how the world stands when the step begins, and touches nothing but that craft's own bodies and joints. Only putting
//! it on needs the world to itself. So a load asks for [`Burden`], which the [`World`] is and a [`Notebook`] is too: the
//! notebook reads the world and writes down what it is told, and [`World::take`] does it all in the same order, craft by
//! craft. The world is then as it would be had each craft loaded it in turn, bit for bit, however many threads there were.

mod together;

use kn_articulation::{ExternalKind, ExternalSide};
use kn_body::{Place, Pose};
use kn_constraint::Settings;
use kn_math::{DQuat, DVec3};
use kn_units::{Newtons, Seconds};

use super::external::{Sides, rubs};
use super::{AddedInertia, BodyDamping, BodyId, ExternalRowId, JointId, Payload, RowSide, World};
use crate::{Drive, JointMotion, MassProperties};

/// What a craft's loads for the coming step are put on: the world, or a [`Notebook`] of what is to be put on it.
pub trait Burden {
    /// The world as it stands.
    fn world(&self) -> &World;
    /// The world itself, where something is to be made in it or taken out: none of a notebook's.
    fn whole(&mut self) -> Option<&mut World>;
    /// See [`World::apply_force`].
    fn apply_force(&mut self, body: BodyId, force: DVec3, point: DVec3);
    /// See [`World::set_body_damping`].
    fn set_body_damping(&mut self, body: BodyId, damping: BodyDamping) -> bool;
    /// See [`World::set_body_drag`].
    fn set_body_drag(&mut self, body: BodyId, drag: BodyDamping) -> bool;
    /// See [`World::set_added_inertia`].
    fn set_added_inertia(&mut self, body: BodyId, added: AddedInertia) -> bool;
    /// See [`World::set_joint_drive`].
    fn set_joint_drive(&mut self, joint: JointId, drive: Drive);
    /// See [`World::set_body_payload`].
    fn set_body_payload(&mut self, body: BodyId, payload: Payload, entry: DVec3) -> bool;
    /// See [`World::set_external_row`].
    fn set_external_row(&mut self, row: ExternalRowId, kind: ExternalKind) -> bool;
    /// See [`World::set_external_row_sides`].
    fn set_external_row_sides(&mut self, row: ExternalRowId, sides: &[RowSide]) -> bool;
    /// See [`World::tie_friction`].
    fn tie_friction(&mut self, row: ExternalRowId, normal: ExternalRowId, mu: f64, cohesion: Newtons) -> bool;

    /// See [`World::pose`].
    fn pose(&self, body: BodyId) -> Option<Pose> {
        self.world().pose(body)
    }
    /// See [`World::velocity`].
    fn velocity(&self, body: BodyId) -> Option<(DVec3, DVec3)> {
        self.world().velocity(body)
    }
    /// See [`World::mass`].
    fn mass(&self, body: BodyId) -> Option<MassProperties> {
        self.world().mass(body)
    }
    /// See [`World::body_payload`].
    fn body_payload(&self, body: BodyId) -> Option<Payload> {
        self.world().body_payload(body)
    }
    /// See [`World::joint_motion`].
    fn joint_motion(&self, joint: JointId) -> Option<JointMotion> {
        self.world().joint_motion(joint)
    }
    /// See [`World::settings`].
    fn settings(&self) -> &Settings {
        self.world().settings()
    }
}

impl Burden for World {
    fn world(&self) -> &World {
        self
    }
    fn whole(&mut self) -> Option<&mut World> {
        Some(self)
    }
    fn apply_force(&mut self, body: BodyId, force: DVec3, point: DVec3) {
        World::apply_force(self, body, force, point);
    }
    fn set_body_damping(&mut self, body: BodyId, damping: BodyDamping) -> bool {
        World::set_body_damping(self, body, damping)
    }
    fn set_body_drag(&mut self, body: BodyId, drag: BodyDamping) -> bool {
        World::set_body_drag(self, body, drag)
    }
    fn set_added_inertia(&mut self, body: BodyId, added: AddedInertia) -> bool {
        World::set_added_inertia(self, body, added)
    }
    fn set_joint_drive(&mut self, joint: JointId, drive: Drive) {
        World::set_joint_drive(self, joint, drive);
    }
    fn set_body_payload(&mut self, body: BodyId, payload: Payload, entry: DVec3) -> bool {
        World::set_body_payload(self, body, payload, entry)
    }
    fn set_external_row(&mut self, row: ExternalRowId, kind: ExternalKind) -> bool {
        World::set_external_row(self, row, kind)
    }
    fn set_external_row_sides(&mut self, row: ExternalRowId, sides: &[RowSide]) -> bool {
        World::set_external_row_sides(self, row, sides)
    }
    fn tie_friction(&mut self, row: ExternalRowId, normal: ExternalRowId, mu: f64, cohesion: Newtons) -> bool {
        World::tie_friction(self, row, normal, mu, cohesion)
    }
}

/// One thing to be put on the world. The matrices stand apart: a list of notes is copied over and over, and most are of rows.
#[derive(Clone, Debug)]
enum Note {
    Force(BodyId, DVec3, DVec3),
    Damping(BodyId, Box<BodyDamping>),
    Drag(BodyId, Box<BodyDamping>),
    Added(BodyId, Box<AddedInertia>),
    Drive(JointId, Drive),
    Payload(BodyId, Box<(Payload, DVec3)>),
    Row(ExternalRowId, ExternalKind),
    /// A row's sides as the world keeps them: how many of [`Notes::sides`], which are far longer than any other note, are its; none where it refuses them.
    Sides(ExternalRowId, Option<usize>),
    /// A row, the one it rubs under, how and with what cohesion.
    Friction([ExternalRowId; 2], f64, Newtons),
}

/// What a [`Notebook`] holds, for [`World::take`].
#[derive(Clone, Debug, Default)]
pub struct Notes {
    notes: Vec<Note>,
    /// The sides of its rows, in the order they are noted.
    sides: Vec<ExternalSide>,
}

/// Room for what a vehicle on four wheels notes.
const ROOM: usize = 32;

/// Loads written down over a world that others read too. What is written is not read back: a payload noted here is not
/// yet what [`Burden::body_payload`] gives.
pub struct Notebook<'w> {
    world: &'w World,
    /// The world's, or with a longer step for loads that are to stand for several ([`Notebook::for_steps`]).
    settings: Settings,
    /// How long from now the middle of those steps is, s: where bodies are read then.
    ahead: f64,
    held: Notes,
}

impl<'w> Notebook<'w> {
    /// An empty one over `world`.
    #[must_use]
    pub const fn new(world: &'w World) -> Self {
        Self { world, settings: world.settings, ahead: 0.0, held: Notes { notes: Vec::new(), sides: Vec::new() } }
    }

    /// An empty one over `world` for loads that stand for `steps` of its steps ([`Held`]): who asks how long the step is reads as much, and who asks
    /// where a body is reads where it will be in the middle of them as it moves now. Held as it was at their start, a spring's or the water's push
    /// would come half that time late, which feeds what swings on it.
    #[must_use]
    pub fn for_steps(world: &'w World, steps: u32) -> Self {
        let mut book = Self::new(world);
        let step = world.settings.step.value();
        book.settings.step = Seconds::new(step * f64::from(steps.max(1)));
        book.ahead = 0.5 * step * f64::from(steps.max(1) - 1);
        book
    }

    fn note(&mut self, note: Note) {
        if self.held.notes.is_empty() {
            self.held.notes.reserve(ROOM);
        }
        self.held.notes.push(note);
    }

    /// An empty one over `world` with room for `notes` of them, for who knows about how many come: a note is some eighty bytes, and
    /// a list that grows copies them all.
    #[must_use]
    pub fn with_room(world: &'w World, notes: usize) -> Self {
        let held = Notes { notes: Vec::with_capacity(notes), sides: Vec::new() };
        Self { held, ..Self::new(world) }
    }

    /// What was written.
    #[must_use]
    pub fn close(self) -> Notes {
        self.held
    }

    /// What was written, its forces apart from the rest: they are put on at each of the steps it is for ([`Held::again`]), the first with them.
    #[must_use]
    pub fn hold(mut self) -> (Notes, Held) {
        let mut held = Held::default();
        let notes = core::mem::take(&mut self.held.notes);
        for note in notes {
            match note {
                // One for no body of the world's is refused as ever.
                Note::Force(body, force, at) if let Some(pose) = self.pose(body) => {
                    held.0.push((body, force, at - pose.position));
                }
                note => self.held.notes.push(note),
            }
        }
        (self.held, held)
    }

    /// Whether the world will take something for `body`, `valid` in itself: it moves.
    fn takes(&self, body: BodyId, valid: bool) -> bool {
        valid && self.world.moves(body)
    }
}

impl Burden for Notebook<'_> {
    fn world(&self) -> &World {
        self.world
    }
    fn settings(&self) -> &Settings {
        &self.settings
    }
    fn pose(&self, body: BodyId) -> Option<Pose> {
        let pose = self.world.pose(body)?;
        if self.ahead == 0.0 {
            return Some(pose);
        }
        let (v, w) = self.world.velocity(body)?;
        let turn = DQuat::from_vec4((0.5 * self.ahead * w).extend(1.0)).normalize();
        Some(Pose::new(pose.position + self.ahead * v, (turn * pose.rotation).normalize()))
    }
    fn whole(&mut self) -> Option<&mut World> {
        None
    }
    fn apply_force(&mut self, body: BodyId, force: DVec3, point: DVec3) {
        self.note(Note::Force(body, force, point));
    }
    // One the world will refuse is noted too: it counts it ([`World::refused`]).
    fn set_body_damping(&mut self, body: BodyId, damping: BodyDamping) -> bool {
        self.note(Note::Damping(body, Box::new(damping)));
        self.takes(body, damping.is_valid())
    }
    fn set_body_drag(&mut self, body: BodyId, drag: BodyDamping) -> bool {
        self.note(Note::Drag(body, Box::new(drag)));
        self.takes(body, drag.is_valid())
    }
    fn set_added_inertia(&mut self, body: BodyId, added: AddedInertia) -> bool {
        self.note(Note::Added(body, Box::new(added)));
        self.takes(body, added.is_valid())
    }
    fn set_joint_drive(&mut self, joint: JointId, drive: Drive) {
        self.note(Note::Drive(joint, drive));
    }
    fn set_body_payload(&mut self, body: BodyId, payload: Payload, entry: DVec3) -> bool {
        self.note(Note::Payload(body, Box::new((payload, entry))));
        self.takes(body, payload.is_valid() && entry.is_finite())
    }
    fn set_external_row(&mut self, row: ExternalRowId, kind: ExternalKind) -> bool {
        self.note(Note::Row(row, kind));
        self.world.takes_row(row, kind)
    }
    fn set_external_row_sides(&mut self, row: ExternalRowId, sides: &[RowSide]) -> bool {
        let sides = self.world.fitting(row, sides);
        let count = sides.map(|sides| {
            let before = self.held.sides.len();
            if before == 0 {
                self.held.sides.reserve(ROOM / 2);
            }
            self.held.sides.extend(sides.into_iter().flatten());
            self.held.sides.len() - before
        });
        self.note(Note::Sides(row, count));
        count.is_some()
    }
    // The kind the row has by then may be among the notes, so whether it takes a cap is seen when they are taken.
    fn tie_friction(&mut self, row: ExternalRowId, normal: ExternalRowId, mu: f64, cohesion: Newtons) -> bool {
        self.note(Note::Friction([row, normal], mu, cohesion));
        row != normal && rubs(mu, cohesion)
    }
}

/// The forces of a craft's loads, to be put on it again at each step until they are worked out anew: a craft far from the player is loaded once a frame
/// (`docs/design/lod.md` §2, tier 1). What else it noted, its added mass, its drags and its rows, the world keeps until told otherwise.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Held(Vec<(BodyId, DVec3, DVec3)>);

impl Held {
    /// Whether it holds nothing.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.0.is_empty()
    }

    /// Puts its forces on `world` for the coming step, each as far from its body's centre as it was.
    pub fn again(&self, world: &mut World) {
        for &(body, force, from) in &self.0 {
            if let Some(pose) = world.pose(body) {
                world.apply_force(body, force, pose.position + from);
            }
        }
    }
}

impl Notes {
    /// What each of `all` holds, one after the other.
    #[must_use]
    pub fn joined(all: Vec<Self>) -> Self {
        let mut whole = Self {
            notes: Vec::with_capacity(all.iter().map(|n| n.notes.len()).sum()),
            sides: Vec::with_capacity(all.iter().map(|n| n.sides.len()).sum()),
        };
        for mut next in all {
            whole.notes.append(&mut next.notes);
            whole.sides.append(&mut next.sides);
        }
        whole
    }
}

impl World {
    /// Puts on the world what a [`Notebook`] holds, in the order it was written.
    pub fn take(&mut self, notes: Notes) {
        let mut noted = &notes.sides[..];
        for note in notes.notes {
            self.put_on(note, &mut noted);
        }
    }

    /// Puts one note on the world, its row's sides the next of `noted`.
    fn put_on(&mut self, note: Note, noted: &mut &[ExternalSide]) {
        match note {
            Note::Force(body, force, point) => self.apply_force(body, force, point),
            Note::Damping(body, damping) => {
                let _ = self.set_body_damping(body, *damping);
            }
            Note::Drag(body, drag) => {
                let _ = self.set_body_drag(body, *drag);
            }
            Note::Added(body, added) => {
                let _ = self.set_added_inertia(body, *added);
            }
            Note::Drive(joint, drive) => self.set_joint_drive(joint, drive),
            Note::Payload(body, load) => {
                let (payload, entry) = *load;
                let _ = self.set_body_payload(body, payload, entry);
            }
            Note::Row(row, kind) => {
                let _ = self.set_external_row(row, kind);
            }
            Note::Sides(row, count) => {
                let sides = count.map(|count| next_sides(count, noted));
                let _ = self.lay_sides(row, sides);
            }
            Note::Friction([row, normal], mu, cohesion) => {
                let _ = self.tie_friction(row, normal, mu, cohesion);
            }
        }
    }

    /// Whether `body` moves: it is there, and is neither static nor removed.
    fn moves(&self, body: BodyId) -> bool {
        self.bodies.get(self.at(body)).is_some_and(|b| matches!(b.place, Place::Link { .. }))
    }
}

/// The next `count` of `noted` as a row's sides: the world keeps them from the first place on.
fn next_sides(count: usize, noted: &mut &[ExternalSide]) -> Sides {
    let (its, rest) = noted.split_at_checked(count).unwrap_or((noted, &[]));
    *noted = rest;
    let mut sides = [None; 3];
    for (kept, side) in sides.iter_mut().zip(its) {
        *kept = Some(*side);
    }
    sides
}
