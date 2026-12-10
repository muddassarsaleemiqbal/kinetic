//! `kn-play`: plays the game as the agent player (plan, section 13.3).
//!
//! `kn-play [--game PATH] [--port N] [--lab NAME] [SCRIPT]` starts the game silently with `--agent` (and
//! `--lab NAME`, as a person would start it from the command line), connects, sends each command
//! of the script (one JSON command a line; `#` starts a comment; stdin when no script is named) and prints each
//! reply. The screenshots it asks for are the agent player's eyes. The game runs as a background app, with no Dock
//! icon (`bundle`).

mod bundle;

use std::io::{BufRead, BufReader, Read, Write};
use std::net::TcpStream;
use std::process::{Child, Command as Process, ExitCode};
use std::time::Duration;

struct Options {
    game: String,
    port: u16,
    script: Option<String>,
    lab: Option<String>,
}

fn options() -> Result<Options, String> {
    let mut o = Options { game: "target/debug/kinetic".into(), port: 47_011, script: None, lab: None };
    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--game" => o.game = args.next().ok_or("--game needs a path")?,
            "--lab" => o.lab = Some(args.next().ok_or("--lab needs a name")?),
            "--port" => o.port = args.next().and_then(|p| p.parse().ok()).ok_or("--port needs a number")?,
            _ => o.script = Some(arg),
        }
    }
    Ok(o)
}

fn start(o: &Options) -> Result<(Child, TcpStream), String> {
    let address = format!("127.0.0.1:{}", o.port);
    let mut game = Process::new(bundle::program(&o.game));
    game.args(["--agent", &address]);
    if let Some(lab) = &o.lab {
        game.args(["--lab", lab]);
    }
    let child = game.env("KINETIC_SILENT", "1").spawn().map_err(|e| format!("cannot start {}: {e}", o.game))?;
    for _ in 0..600 {
        if let Ok(stream) = TcpStream::connect(&address) {
            return Ok((child, stream));
        }
        std::thread::sleep(Duration::from_millis(100));
    }
    Err(format!("the game did not open {address} within 60 s"))
}

fn script(o: &Options) -> Result<String, String> {
    match &o.script {
        Some(path) => std::fs::read_to_string(path).map_err(|e| format!("cannot read {path}: {e}")),
        None => {
            let mut text = String::new();
            std::io::stdin().read_to_string(&mut text).map_err(|e| e.to_string())?;
            Ok(text)
        }
    }
}

fn play(o: &Options) -> Result<(), String> {
    let text = script(o)?;
    let (mut child, stream) = start(o)?;
    let mut out = stream.try_clone().map_err(|e| e.to_string())?;
    let mut replies = BufReader::new(stream).lines();
    for line in text.lines().map(str::trim).filter(|l| !l.is_empty() && !l.starts_with('#')) {
        writeln!(out, "{line}").map_err(|e| e.to_string())?;
        let reply = replies.next().ok_or("the game closed the connection")?.map_err(|e| e.to_string())?;
        println!("{line}\n  -> {reply}");
    }
    let _ = writeln!(out, r#"{{"cmd":"quit"}}"#);
    let _ = child.wait();
    Ok(())
}

fn main() -> ExitCode {
    match options().and_then(|o| play(&o)) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("kn-play: {e}");
            ExitCode::FAILURE
        }
    }
}
