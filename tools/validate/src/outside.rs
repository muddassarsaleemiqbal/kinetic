//! The outside tools: each solves a case from a deck or a model the case writes, in a folder of its own, and prints
//! what it read as lines of `kn <name> <value>`, a reading's name.

use std::collections::BTreeMap;
use std::io::ErrorKind;
use std::path::Path;
use std::process::Command;

/// The reader of flat Modelica models, run by Python with SciPy.
const FLAT: &str = include_str!("../models/flat.py");

/// A case as an outside tool takes it.
#[derive(Clone, Copy, Debug)]
pub enum Outside {
    /// A SPICE deck without its title line, for ngspice's batch mode.
    Spice(fn() -> String),
    /// A flat Modelica model of this name.
    Modelica(&'static str, fn() -> String),
}

/// What came of asking an outside tool.
#[derive(Clone, Debug, PartialEq)]
pub enum Answer {
    /// Its readings, by name, and which tool gave them.
    Read(BTreeMap<String, f64>, String),
    /// The tool is not on this machine.
    NotRun(String),
    /// It is, and it failed.
    Failed(String),
}

impl Outside {
    /// The file a case `id` is written to, and its text.
    #[must_use]
    pub fn file(&self, id: &str) -> (String, String) {
        match self {
            Self::Spice(deck) => (format!("{id}.cir"), format!("* Kinetic validation case {id}\n{}.end\n", deck())),
            Self::Modelica(name, model) => (format!("{name}.mo"), model()),
        }
    }

    /// Writes case `id` into `folder` and solves it there.
    #[must_use]
    pub fn solve(&self, id: &str, folder: &Path) -> Answer {
        let (file, text) = self.file(id);
        if let Err(why) = std::fs::write(folder.join(&file), text) {
            return Answer::Failed(format!("could not write {file}: {why}"));
        }
        match self {
            Self::Spice(_) => {
                let program = named("KINETIC_NGSPICE", "ngspice");
                ask(Command::new(&program).args(["-b", &file]).current_dir(folder), &program)
            }
            Self::Modelica(name, _) => {
                if let Ok(program) = std::env::var("KINETIC_MODELICA") {
                    return ask(Command::new(&program).args([&file, *name]).current_dir(folder), &program);
                }
                if let Err(why) = std::fs::write(folder.join("flat.py"), FLAT) {
                    return Answer::Failed(format!("could not write flat.py: {why}"));
                }
                let program = named("KINETIC_PYTHON", "python3");
                ask(Command::new(&program).args(["flat.py", &file]).current_dir(folder), "SciPy")
            }
        }
    }
}

/// The program `variable` names, or `usual`.
fn named(variable: &str, usual: &str) -> String {
    std::env::var(variable).unwrap_or_else(|_| usual.to_owned())
}

/// Runs `command` and reads its answer; `tool` is what to call it. A tool that exits with 3 says that it lacks
/// something it needs.
fn ask(command: &mut Command, tool: &str) -> Answer {
    let out = match command.output() {
        Ok(out) => out,
        Err(why) if why.kind() == ErrorKind::NotFound => return Answer::NotRun(format!("{tool} is not installed")),
        Err(why) => return Answer::Failed(format!("{tool} could not be run: {why}")),
    };
    let complaint = String::from_utf8_lossy(&out.stderr);
    if out.status.code() == Some(3) {
        return Answer::NotRun(complaint.trim().to_owned());
    }
    let read = parse(&String::from_utf8_lossy(&out.stdout));
    if out.status.success() && !read.is_empty() {
        Answer::Read(read, tool.to_owned())
    } else {
        Answer::Failed(format!("{tool} gave no answer ({}): {}", out.status, complaint.trim()))
    }
}

/// The `kn <name> <value>` lines of `text`.
fn parse(text: &str) -> BTreeMap<String, f64> {
    text.lines()
        .filter_map(|line| {
            let mut words = line.split_whitespace();
            let (tag, name, value) = (words.next()?, words.next()?, words.next()?);
            (tag == "kn").then(|| Some((name.to_owned(), value.parse().ok()?)))?
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn answers_are_read_by_name_and_a_missing_tool_is_not_a_pass() {
        let read = parse("Circuit: x\nkn v50 3.934700e+00\nkn bad\nkn t nan?\n  kn i 2\n");
        assert_eq!(read.len(), 2);
        assert_eq!(read.get("v50"), Some(&3.9347));
        let gone = ask(&mut Command::new("no-such-tool-as-this"), "this");
        assert_eq!(gone, Answer::NotRun("this is not installed".to_owned()));
    }
}
