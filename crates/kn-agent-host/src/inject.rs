//! Carries out the agent player's commands, one a frame, as input messages ([`super::input`]) and pictures of the
//! screen ([`super::film`]).

use std::collections::VecDeque;

use bevy::prelude::*;
use bevy::window::PrimaryWindow;
use kn_agent::{Command, Reply};

use super::film::Film;
use super::input::{Inputs, key, mouse, turn};
use super::link::Channel;
use super::screen::Screen;

/// What the agent player is in the middle of.
#[derive(Resource, Default)]
pub(crate) struct Pending {
    frame: u64,
    /// The steps of the command being carried out still to come, one a frame.
    steps: VecDeque<Command>,
    /// Frames still to let by before the next step.
    waiting: u32,
    /// A command has been taken and not answered.
    owed: bool,
    /// The path of the last picture or film it took.
    saved: Option<String>,
    /// Where the pointer was last moved to, for the next move's delta.
    pointer: Option<Vec2>,
}

/// One frame of the agent player: go on with the command in hand, one step a frame, and answer it once all its steps
/// are done and all its pictures are on disk; or take the next.
pub(crate) fn step(
    mut commands: Commands,
    channel: Res<Channel>,
    screen: Res<Screen>,
    mut film: ResMut<Film>,
    mut pending: ResMut<Pending>,
    mut inputs: Inputs,
    window: Query<Entity, With<PrimaryWindow>>,
) {
    let pending = &mut *pending;
    pending.frame += 1;
    if let Some((dx, dy)) = film.roll(&mut commands, &screen) {
        turn(&mut inputs, dx, dy);
        return;
    }
    if pending.waiting > 0 {
        pending.waiting -= 1;
        return;
    }
    if pending.steps.is_empty() {
        if pending.owed {
            if film.saving() {
                return;
            }
            pending.owed = false;
            let frame = pending.frame;
            let reply = match (film.failed(), pending.saved.take()) {
                (Some(reason), _) => Reply::Refused { reason },
                (None, Some(path)) => Reply::Saved { path, frame },
                (None, None) => Reply::Done { frame },
            };
            let _ = channel.replies.send(reply);
        }
        let Some(command) = channel.next() else { return };
        pending.owed = true;
        pending.steps = flat(command);
    }
    let Some(command) = pending.steps.pop_front() else { return };
    let Ok(id) = window.single() else {
        refuse(pending, &channel, "no window".into());
        return;
    };
    match command {
        Command::Key { code, down } => {
            if let Err(reason) = key(&mut inputs, id, &code, down) {
                refuse(pending, &channel, reason);
            }
        }
        Command::MouseMove { .. }
        | Command::MouseMotion { .. }
        | Command::MouseButton { .. }
        | Command::Wheel { .. } => mouse(&mut inputs, id, &mut pending.pointer, command),
        Command::Wait { frames } => pending.waiting = frames,
        Command::Screenshot { path } => {
            film.shoot(&mut commands, &screen, path.clone().into());
            pending.saved = Some(path);
        }
        Command::Record { frames, path, dx, dy } => {
            if let Err(reason) = film.start(frames, &path, (dx, dy)) {
                refuse(pending, &channel, reason);
                return;
            }
            pending.saved = Some(path);
        }
        Command::Together { .. } => {}
        Command::Quit => {
            inputs.quit();
        }
    }
}

/// A command as single steps, those of a movement one after another.
fn flat(command: Command) -> VecDeque<Command> {
    match command {
        Command::Together { steps } => steps.into_iter().flat_map(flat).collect(),
        one => VecDeque::from([one]),
    }
}

/// Answers the command in hand with why it could not be carried out, and drops what was left of it.
fn refuse(pending: &mut Pending, channel: &Channel, reason: String) {
    pending.steps.clear();
    pending.saved = None;
    pending.owed = false;
    let _ = channel.replies.send(Reply::Refused { reason });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_movement_inside_a_movement_is_the_same_steps_in_order() {
        let wait = |frames| Command::Wait { frames };
        let inner = Command::Together { steps: vec![wait(2), wait(3)] };
        let all = flat(Command::Together { steps: vec![wait(1), inner, wait(4)] });
        assert_eq!(all, [1, 2, 3, 4].map(wait));
    }
}
