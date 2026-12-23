//! The game started for the agent player, and the line to it.

use std::io::{BufRead, BufReader, Lines, Write};
use std::net::TcpStream;
use std::path::{Path, PathBuf};
use std::process::{Child, Command as Process, Stdio};
use std::time::Duration;

use kn_agent::{Bench, Command, Reply};

use crate::bundle;
use crate::stale;

/// How the game is started.
#[derive(Clone, Debug)]
pub struct Options {
    /// The game's program.
    pub game: String,
    /// The local port it listens on.
    pub port: u16,
    /// The lab it opens, as `--lab` takes it.
    pub lab: Option<String>,
    /// On the steady clock, which counts frames instead of seconds.
    pub steady: bool,
    /// What else it is told on its command line.
    pub arguments: Vec<String>,
    /// The file what it prints goes to, if not here.
    pub log: Option<PathBuf>,
    /// Start the game's program even where it was built before the source it is built from was last changed.
    pub old: bool,
}

impl Default for Options {
    fn default() -> Self {
        Self {
            game: "target/debug/kinetic".into(),
            port: 47_011,
            lab: None,
            steady: false,
            arguments: Vec::new(),
            log: None,
            old: false,
        }
    }
}

/// A running game, closed when it is let go.
pub struct Game {
    child: Child,
    out: TcpStream,
    replies: Lines<BufReader<TcpStream>>,
}

impl Game {
    /// Starts the game silently as a background app and connects to it.
    ///
    /// # Errors
    ///
    /// Why it could not be started or reached, in plain words.
    pub fn start(o: &Options) -> Result<Self, String> {
        if !o.old
            && let Some(old) = stale::stale(Path::new(&o.game))
        {
            return Err(format!(
                "{} was built {} s before {} was last changed, so what it shows is the older game: \
                 build it with `cargo build -p kinetic` (`just flicker` does), or allow it with `--old`",
                o.game,
                old.ahead,
                old.newest.display()
            ));
        }
        let address = format!("127.0.0.1:{}", o.port);
        let mut game = Process::new(bundle::program(&o.game, o.port));
        game.args(["--agent", &address]);
        if o.steady {
            game.arg("--steady");
        }
        if let Some(lab) = &o.lab {
            game.args(["--lab", lab]);
        }
        game.args(&o.arguments);
        if let Some(log) = &o.log {
            let file = std::fs::File::create(log).map_err(|e| format!("cannot write {}: {e}", log.display()))?;
            game.stdout(Stdio::from(file.try_clone().map_err(|e| e.to_string())?)).stderr(Stdio::from(file));
        }
        let mut child = game.env("KINETIC_SILENT", "1").spawn().map_err(|e| format!("cannot start {}: {e}", o.game))?;
        for _ in 0..600 {
            if let Ok(stream) = TcpStream::connect(&address) {
                let out = stream.try_clone().map_err(|e| e.to_string())?;
                return Ok(Self { child, out, replies: BufReader::new(stream).lines() });
            }
            if let Ok(Some(status)) = child.try_wait() {
                return Err(format!("the game ended before it opened {address}: {status}"));
            }
            std::thread::sleep(Duration::from_millis(100));
        }
        let _ = child.kill();
        Err(format!("the game did not open {address} within 60 s"))
    }

    /// Sends one line and returns the game's reply to it.
    ///
    /// # Errors
    ///
    /// That the connection closed.
    pub fn say(&mut self, line: &str) -> Result<String, String> {
        writeln!(self.out, "{line}").map_err(|e| e.to_string())?;
        self.replies.next().ok_or("the game closed the connection")?.map_err(|e| e.to_string())
    }

    /// Sends one command and waits until it is carried out.
    ///
    /// # Errors
    ///
    /// Why it was refused, or that the connection closed.
    pub fn play(&mut self, command: &Command) -> Result<(), String> {
        let line = serde_json::to_string(command).map_err(|e| e.to_string())?;
        let reply = self.say(&line)?;
        match serde_json::from_str(&reply) {
            Ok(Reply::Refused { reason }) => Err(reason),
            Ok(_) => Ok(()),
            Err(e) => Err(format!("not a reply ({e}): {reply}")),
        }
    }
}

impl Drop for Game {
    fn drop(&mut self) {
        let _ = writeln!(self.out, r#"{{"cmd":"quit"}}"#);
        for _ in 0..100 {
            if !matches!(self.child.try_wait(), Ok(None)) {
                return;
            }
            std::thread::sleep(Duration::from_millis(100));
        }
        // It did not close when asked: this game was started here, for this run alone.
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

/// Every lab's benches, as the game at `game` prints them for `--benches`.
///
/// # Errors
///
/// Why the list could not be had.
pub fn benches(game: &str) -> Result<Vec<Bench>, String> {
    let game = Path::new(game).canonicalize().map_err(|e| format!("cannot find {game}: {e}"))?;
    let out = Process::new(game).arg("--benches").output().map_err(|e| format!("cannot run the game: {e}"))?;
    let text = String::from_utf8_lossy(&out.stdout);
    text.lines().map(|l| serde_json::from_str(l).map_err(|e| format!("not a bench ({e}): {l}"))).collect()
}
