//! The connection: a thread that accepts the agent player, reads one command a line and writes one reply a line.

use std::io::{BufRead, BufReader, Write};
use std::net::TcpListener;
use std::sync::Mutex;
use std::sync::mpsc::{Receiver, Sender, channel};

use bevy::prelude::*;
use kn_agent::{Command, Reply, parse_command};

/// Where the agent player connects, from `--agent ADDRESS`.
pub struct Link(String);

impl Link {
    /// The address after `--agent`, if the game was started with one.
    #[must_use]
    pub fn from_args(mut args: impl Iterator<Item = String>) -> Option<Self> {
        while let Some(arg) = args.next() {
            if arg == "--agent" {
                return args.next().map(Self);
            }
        }
        None
    }

    /// Listens on the address on its own thread and hands its commands to the game.
    pub(crate) fn listen(&self) -> Channel {
        let (to_game, commands) = channel::<Command>();
        let (replies_tx, replies) = channel::<Reply>();
        let address = self.0.clone();
        std::thread::spawn(move || serve(&address, &to_game, &replies));
        Channel { commands: Mutex::new(commands), replies: replies_tx }
    }
}

/// The game's end of the connection.
#[derive(Resource)]
pub(crate) struct Channel {
    commands: Mutex<Receiver<Command>>,
    pub(crate) replies: Sender<Reply>,
}

impl Channel {
    /// The next command, if one has arrived.
    pub(crate) fn next(&self) -> Option<Command> {
        self.commands.lock().ok().and_then(|r| r.try_recv().ok())
    }
}

fn serve(address: &str, to_game: &Sender<Command>, replies: &Receiver<Reply>) {
    let Ok(listener) = TcpListener::bind(address) else {
        error!("agent player: cannot listen on {address}");
        return;
    };
    info!("agent player: listening on {address}");
    let Ok((stream, _)) = listener.accept() else {
        return;
    };
    let Ok(mut out) = stream.try_clone() else {
        return;
    };
    for line in BufReader::new(stream).lines() {
        let Ok(line) = line else { break };
        if line.trim().is_empty() {
            continue;
        }
        let reply = match parse_command(&line) {
            Ok(command) => {
                if to_game.send(command).is_err() {
                    break;
                }
                match replies.recv() {
                    Ok(reply) => reply,
                    Err(_) => break,
                }
            }
            Err(reason) => Reply::Refused { reason },
        };
        let text = serde_json::to_string(&reply).unwrap_or_default();
        if writeln!(out, "{text}").is_err() {
            break;
        }
    }
}
