//! `kn-play`: plays the game as the agent player (plan, section 13.3).
//!
//! `kn-play [--game PATH] [--port N] [--lab NAME] [--steady] [--old] [--far METRES] [SCRIPT]` starts the game silently with
//! `--agent` (and `--lab NAME`, as a person would start it from the command line), connects, sends each command
//! of the script (one JSON command a line; `#` starts a comment; stdin when no script is named) and prints each
//! reply. The screenshots it asks for are the agent player's eyes. The game runs as a background app, with no Dock
//! icon.

use std::io::Read;
use std::process::ExitCode;

use kn_play::{Game, Options};

fn options() -> Result<(Options, Option<String>), String> {
    let (mut o, mut script) = (Options::default(), None);
    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--game" => o.game = args.next().ok_or("--game needs a path")?,
            "--lab" => o.lab = Some(args.next().ok_or("--lab needs a name")?),
            "--port" => o.port = args.next().and_then(|p| p.parse().ok()).ok_or("--port needs a number")?,
            "--steady" => o.steady = true,
            "--old" => o.old = true,
            "--far" => o.arguments.extend([arg, args.next().ok_or("--far needs metres")?]),
            _ => script = Some(arg),
        }
    }
    Ok((o, script))
}

fn text(script: Option<String>) -> Result<String, String> {
    match script {
        Some(path) => std::fs::read_to_string(&path).map_err(|e| format!("cannot read {path}: {e}")),
        None => {
            let mut text = String::new();
            std::io::stdin().read_to_string(&mut text).map_err(|e| e.to_string())?;
            Ok(text)
        }
    }
}

fn play() -> Result<(), String> {
    let (o, script) = options()?;
    let text = text(script)?;
    let mut game = Game::start(&o)?;
    for line in text.lines().map(str::trim).filter(|l| !l.is_empty() && !l.starts_with('#')) {
        let reply = game.say(line)?;
        println!("{line}\n  -> {reply}");
    }
    Ok(())
}

fn main() -> ExitCode {
    match play() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("kn-play: {e}");
            ExitCode::FAILURE
        }
    }
}
