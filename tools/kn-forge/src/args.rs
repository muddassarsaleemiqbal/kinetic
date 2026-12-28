//! The command line, read: `kn-forge <command> [scenes] [options]`.

/// What to do.
#[derive(Clone, Debug, PartialEq)]
pub enum Command {
    /// List every design and its scenes.
    List,
    /// Run scenes against their budgets.
    Run(Ask),
    /// Check scenes' hashes on one thread and several.
    Hash(Ask),
    /// Save scenes part way through, read them back, and check they go on bit for bit.
    Save(Ask),
    /// Run scenes for hours against the wall clock, for the quality gate's long runs.
    Soak(Ask),
    /// Print how to use it.
    Help,
}

/// Which scenes, and how.
#[derive(Clone, Debug, PartialEq)]
pub struct Ask {
    /// Scenes, designs, or `all`.
    pub picks: Vec<String>,
    /// The scales to run each at.
    pub scales: Vec<u32>,
    /// Frames measured; each scene's design's default if not given.
    pub frames: Option<u32>,
    /// Frames run before measuring; each scene's design's default if not given.
    pub warm: Option<u32>,
    /// The seed, for the scenes built from one.
    pub seed: u64,
    /// The wall clock's limit on one run, s (the core gate's scenes), none if not positive.
    pub cap_s: f64,
    /// Also check each run's hash on one thread and several (`run` only; `hash` always does).
    pub check: bool,
    /// Fail on a budget over, not only on a fault.
    pub strict: bool,
    /// Where to write the JSON report.
    pub json: Option<String>,
    /// How long a soak runs, hours, and how long each of its stretches is, hours.
    pub hours: (f64, f64),
    /// Make each run panic once its scene is measured: the fault the forge must contain (plan 1.42).
    pub inject: bool,
    /// Run every scene whole, nothing simplified for being far from the player.
    pub whole: bool,
}

impl Default for Ask {
    fn default() -> Self {
        Self {
            picks: Vec::new(),
            scales: vec![1],
            frames: None,
            warm: None,
            seed: 1,
            cap_s: 180.0,
            check: false,
            strict: false,
            json: None,
            hours: (4.0, 1.0),
            inject: false,
            whole: false,
        }
    }
}

/// How to use it.
pub const USAGE: &str = "\
kn-forge, the game's command line, headless (plan 1.42)

  kn-forge list
      every design and its scenes
  kn-forge run <scene | design | all>... [options]
      each scene at each scale against its budget; exits 1 on a fault (a panic, a fault count, a hash that
      differs), and with --strict on a budget over too
  kn-forge hash <scene | design | all>... [--scale K] [--frames N]
      each scene's hash after N frames on one thread and on several
  kn-forge save <scene | design | all>... [--scale K] [--warm N] [--frames M]
      each scene saved after N frames, read back into a copy, and both run M more: bit for bit, or a fault
  kn-forge soak <scene | design | all>... [--hours H] [--stretch H] [--scale K]
      each scene built once and stepped for H hours, cut into stretches of H hours, for the quality gate's
      long runs: no fault, the memory at the end within 1 % of the memory after the first stretch, and the
      last stretch's average frame within 10 % of the first's

options:
  --scale 1,2,4,8   scales (default 1)
  --frames N        frames measured (default: the design's own bench's)
  --warm N          frames run first (default: the design's own bench's)
  --seed N          seed, for the core gate's scenes (default 1)
  --cap S           wall-clock limit on one core gate run, s (default 180; 0 for none)
  --check           run: also check each scene's hash on one thread and several
  --strict          run: a budget over fails the run
  --whole           every scene in full, nothing simplified for being far from the player
  --hours H         soak: how long each scene runs (default 4)
  --stretch H       soak: how long each stretch is (default 1)
  --json FILE       run, hash, soak: also write every report as JSON
  --inject-panic    run: each run panics once measured, to show the fault contained and its crash report

A scene is named in full (T1-trench), by its number (t1) or its word (trench); a design by its name (terrain).";

/// Reads the command line (without the program's name).
///
/// # Errors
///
/// An unknown command or option, an option without its value, or a value that is not a number.
pub fn parse(args: &[String]) -> Result<Command, String> {
    let Some((command, rest)) = args.split_first() else {
        return Ok(Command::Help);
    };
    match command.as_str() {
        "list" => Ok(Command::List),
        "help" | "--help" | "-h" => Ok(Command::Help),
        "run" => ask(rest).map(Command::Run),
        "hash" => ask(rest).map(Command::Hash),
        "save" => ask(rest).map(Command::Save),
        "soak" => ask(rest).map(Command::Soak),
        other => Err(format!("unknown command {other:?}")),
    }
}

fn ask(args: &[String]) -> Result<Ask, String> {
    let mut a = Ask::default();
    let mut it = args.iter();
    while let Some(arg) = it.next() {
        let mut value = |what: &str| it.next().cloned().ok_or_else(|| format!("{what} needs a value"));
        match arg.as_str() {
            "--scale" => {
                let v = value("--scale")?;
                a.scales = v.split(',').map(|s| number(s, "--scale")).collect::<Result<_, _>>()?;
            }
            "--frames" => a.frames = Some(number(&value("--frames")?, "--frames")?),
            "--warm" => a.warm = Some(number(&value("--warm")?, "--warm")?),
            "--seed" => a.seed = value("--seed")?.parse().map_err(|_| "--seed needs a number".to_owned())?,
            "--cap" => a.cap_s = value("--cap")?.parse().map_err(|_| "--cap needs a number".to_owned())?,
            "--json" => a.json = Some(value("--json")?),
            "--hours" => a.hours.0 = value("--hours")?.parse().map_err(|_| "--hours needs a number".to_owned())?,
            "--stretch" => {
                a.hours.1 = value("--stretch")?.parse().map_err(|_| "--stretch needs a number".to_owned())?;
            }
            "--check" => a.check = true,
            "--strict" => a.strict = true,
            "--whole" => a.whole = true,
            "--inject-panic" => a.inject = true,
            flag if flag.starts_with("--") => return Err(format!("unknown option {flag:?}")),
            pick => a.picks.push(pick.to_owned()),
        }
    }
    if a.picks.is_empty() {
        return Err("name a scene, a design or all".to_owned());
    }
    if a.scales.is_empty() || a.scales.contains(&0) {
        return Err("--scale needs scales of 1 or more".to_owned());
    }
    Ok(a)
}

fn number(s: &str, what: &str) -> Result<u32, String> {
    s.trim().parse().map_err(|_| format!("{what} needs a whole number, not {s:?}"))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn words(s: &str) -> Vec<String> {
        s.split_whitespace().map(str::to_owned).collect()
    }

    #[test]
    fn a_run_reads_its_scenes_and_options() {
        let Command::Run(a) = parse(&words("run t1 dw3 --scale 1,8 --frames 30 --check --json out.json")).unwrap()
        else {
            panic!("not a run");
        };
        assert_eq!(a.picks, ["t1", "dw3"]);
        assert_eq!(a.scales, [1, 8]);
        assert_eq!((a.frames, a.warm, a.check, a.strict), (Some(30), None, true, false));
        assert_eq!(a.json.as_deref(), Some("out.json"));
    }

    #[test]
    fn mistakes_are_named() {
        assert!(parse(&words("run")).is_err());
        assert!(parse(&words("run t1 --frames")).is_err());
        assert!(parse(&words("run t1 --frames many")).is_err());
        assert!(parse(&words("run t1 --scale 0")).is_err());
        assert!(parse(&words("run t1 --fast")).is_err());
        assert!(parse(&words("build")).is_err());
        assert_eq!(parse(&[]), Ok(Command::Help));
    }
}
