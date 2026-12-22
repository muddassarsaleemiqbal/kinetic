//! `kn-validate`: runs the validation cases and compares them with the outside simulators on this machine.

use std::path::PathBuf;
use std::process::ExitCode;

use kn_validate::elsewhere::ELSEWHERE;
use kn_validate::{cases, report};

const USAGE: &str = "\
kn-validate [CASE...] [options]
  runs every validation case of docs/design/validation.md, or those named (hyd-07, or a domain: ac), against its hand
  value or standard, then against ngspice and SciPy where they are installed
  --list          list the cases and where each is held, and stop
  --engine-only   ask no outside tool
  --readings      print every reading, not only those that missed
  --strict        fail if an outside tool was missing
  --keep DIR      leave the decks and models in DIR
  --json FILE     write the results
KINETIC_NGSPICE and KINETIC_PYTHON name those programs if they are not on the path. KINETIC_MODELICA names a program to
give each model to instead of SciPy: it is run as `PROGRAM Model.mo Model` and must print `kn <name> <value>` for each
variable at the model's StopTime.";

/// The command line, read.
#[derive(Default)]
struct Ask {
    picks: Vec<String>,
    list: bool,
    engine_only: bool,
    readings: bool,
    strict: bool,
    keep: Option<PathBuf>,
    json: Option<PathBuf>,
}

fn parse(args: impl Iterator<Item = String>) -> Result<Ask, String> {
    let mut ask = Ask::default();
    let mut args = args;
    while let Some(a) = args.next() {
        match a.as_str() {
            "--list" => ask.list = true,
            "--engine-only" => ask.engine_only = true,
            "--readings" => ask.readings = true,
            "--strict" => ask.strict = true,
            "--keep" => ask.keep = Some(args.next().ok_or("--keep needs a folder")?.into()),
            "--json" => ask.json = Some(args.next().ok_or("--json needs a file")?.into()),
            _ if a.starts_with('-') => return Err(format!("unknown option {a}")),
            _ => ask.picks.push(a.to_uppercase()),
        }
    }
    let known = |p: &String| cases::all().any(|c| c.id.starts_with(p.as_str()));
    match ask.picks.iter().find(|p| !known(p)) {
        Some(p) => Err(format!("no case here is called {p} (--list names them all)")),
        None => Ok(ask),
    }
}

fn list() {
    for c in cases::all() {
        println!("{:<8} {:?}  here  {}", c.id, c.tier, c.about);
    }
    for e in ELSEWHERE {
        println!("{:<8} {} in {}", e.id, e.test, e.file);
    }
}

fn run(ask: &Ask) -> Result<bool, String> {
    let ours = std::env::temp_dir().join(format!("kn-validate-{}", std::process::id()));
    let folder = ask.keep.clone().unwrap_or_else(|| ours.clone());
    std::fs::create_dir_all(&folder).map_err(|e| format!("could not make {}: {e}", folder.display()))?;
    let picked = |id: &str| ask.picks.is_empty() || ask.picks.iter().any(|p| id.starts_with(p.as_str()));
    let mut outcomes = Vec::new();
    for case in cases::all().filter(|c| picked(c.id)) {
        let outcome = report::run(case, (!ask.engine_only).then_some(folder.as_path()));
        print!("{}", outcome.text(ask.readings));
        outcomes.push(outcome);
    }
    if ask.keep.is_none() {
        // Its own folder, made above under this process's number.
        let _ = std::fs::remove_dir_all(&ours);
    }
    let failed = outcomes.iter().filter(|o| !o.pass()).count();
    let unchecked = outcomes.iter().filter(|o| o.unchecked()).count();
    println!("{} cases, {failed} failed, {unchecked} not compared for want of a tool", outcomes.len());
    if let Some(path) = &ask.json {
        let all: Vec<_> = outcomes.iter().map(report::Outcome::json).collect();
        let text = serde_json::to_string_pretty(&all).map_err(|e| e.to_string())?;
        std::fs::write(path, text).map_err(|e| format!("could not write {}: {e}", path.display()))?;
    }
    Ok(failed == 0 && !(ask.strict && unchecked > 0))
}

fn main() -> ExitCode {
    let ask = match parse(std::env::args().skip(1)) {
        Ok(ask) => ask,
        Err(why) => {
            eprintln!("kn-validate: {why}\n\n{USAGE}");
            return ExitCode::from(2);
        }
    };
    if ask.list {
        list();
        return ExitCode::SUCCESS;
    }
    match run(&ask) {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::FAILURE,
        Err(why) => {
            eprintln!("kn-validate: {why}");
            ExitCode::FAILURE
        }
    }
}
