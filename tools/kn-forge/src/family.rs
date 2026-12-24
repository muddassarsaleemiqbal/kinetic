//! Every design's monster scenes, each design behind one table of functions: its scenes' names, how a name is read,
//! how long a run is by default, how a scene is measured against its budget, and how its hash is checked on one
//! thread and several. The scenes themselves are built by `kn-stress`, the same code the game's labs run.

use kn_stress::soak::{Soak, Soaked};

mod air_water;
mod budget;
mod core;
mod damage;
mod lod;
mod machines;
mod person;
mod shared;
mod terrain;
mod traction;
mod weather;

use crate::report::{Check, Report, Trip};

/// How a scene is run.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Opts {
    /// Its scale (1, 2, 4 or 8 times the design's size).
    pub scale: u32,
    /// Frames measured.
    pub frames: u32,
    /// Frames run before measuring.
    pub warm: u32,
    /// The seed, for the scenes built from one (the core gate's).
    pub seed: u64,
    /// The wall clock's limit on one run, s, for the scenes that keep one (the core gate's); none if not positive.
    pub cap_s: f64,
}

/// One design's scenes.
#[derive(Clone, Copy)]
pub struct Family {
    /// The design's short name (`core`, `terrain`, ...).
    pub name: &'static str,
    /// What its scenes are, in a few words.
    pub about: &'static str,
    /// Its scenes' names, in the design's order.
    pub scenes: fn() -> Vec<&'static str>,
    /// A scene's name read from what a person typed (its full name, its number, its word), if this design has it.
    pub find: fn(&str) -> Option<&'static str>,
    /// A scene's frames measured and frames run first, by default (its design's own bench's).
    pub defaults: fn(&str) -> (u32, u32),
    /// A scene measured against its budget; `None` if it cannot be built.
    pub measure: fn(&str, &Opts) -> Option<Report>,
    /// A scene's hash after a number of frames on one thread and on several, at a scale.
    pub hashes: fn(&str, u32, u32) -> Vec<Check>,
    /// A scene built once and stepped for hours against the wall clock, for the quality gate's long runs
    /// (`roadmap/phase-1-gate.md` row S3); `None` where the design's scenes are not wired for it yet.
    pub soak: Option<Soaking>,
    /// A scene at a scale saved after a number of frames, read back, and stepped on a number more beside the
    /// original; `None` where the design's scenes do not save yet.
    pub save: fn(&str, u32, [u32; 2]) -> Saved,
}

/// A design's long run: its scene at a scale, stepped for as long as the soak says; `None` for a scene that
/// cannot be built.
pub type Soaking = fn(&str, u32, &Soak) -> Option<Soaked>;

/// A save round trip's outcome: `None` where the design does not save yet, else the trip or why it failed.
pub type Saved = Option<Result<Trip, String>>;

/// Every design's scenes, in the order the plan built them.
pub const FAMILIES: [Family; 10] = [
    core::FAMILY,
    terrain::FAMILY,
    traction::FAMILY,
    machines::FAMILY,
    air_water::FAMILY,
    damage::FAMILY,
    weather::FAMILY,
    person::FAMILY,
    lod::FAMILY,
    shared::FAMILY,
];

/// A design by its short name.
#[must_use]
pub fn family(name: &str) -> Option<&'static Family> {
    FAMILIES.iter().find(|f| f.name.eq_ignore_ascii_case(name))
}

/// The scenes a name means: every scene for `all`, a design's for its name, or one scene.
///
/// # Errors
///
/// No scene has the name, or more than one design reads it as a scene of its own (the error lists them).
pub fn resolve(name: &str) -> Result<Vec<(&'static Family, &'static str)>, String> {
    if name.eq_ignore_ascii_case("all") {
        return Ok(FAMILIES.iter().flat_map(|f| (f.scenes)().into_iter().map(move |s| (f, s))).collect());
    }
    if let Some(f) = family(name) {
        return Ok((f.scenes)().into_iter().map(|s| (f, s)).collect());
    }
    let exact: Vec<_> = FAMILIES
        .iter()
        .flat_map(|f| (f.scenes)().into_iter().map(move |s| (f, s)))
        .filter(|(_, s)| s.eq_ignore_ascii_case(name))
        .collect();
    if !exact.is_empty() {
        return Ok(exact);
    }
    let found: Vec<_> = FAMILIES.iter().filter_map(|f| (f.find)(name).map(|s| (f, s))).collect();
    match found.as_slice() {
        [] => Err(format!("no scene or design is called {name:?} (`kn-forge list` lists them)")),
        [one] => Ok(vec![*one]),
        many => {
            let names: Vec<&str> = many.iter().map(|(_, s)| *s).collect();
            Err(format!("{name:?} could be {}: give the full name", names.join(" or ")))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_scene_is_found_by_its_full_name_and_only_in_its_own_design() {
        for f in &FAMILIES {
            for s in (f.scenes)() {
                let got = resolve(s).unwrap();
                assert_eq!(got.len(), 1, "{s}");
                assert_eq!(got[0].0.name, f.name);
                assert_eq!(got[0].1, s);
                assert_eq!((f.find)(s), Some(s), "{s} read back by its own design");
            }
        }
    }

    #[test]
    fn short_names_designs_and_all() {
        assert_eq!(resolve("t1").unwrap()[0].1, "T1-trench");
        assert_eq!(resolve("dw3").unwrap()[0].1, "DW3-fatigue");
        assert_eq!(resolve("c3").unwrap()[0].1, "C3-train");
        assert_eq!(resolve("p3").unwrap()[0].1, "P3-crowd");
        assert_eq!(resolve("g1").unwrap()[0].1, "G1-frame");
        assert_eq!(resolve("person").unwrap().len(), 5);
        assert_eq!(resolve("terrain").unwrap().len(), 8);
        let all = resolve("all").unwrap().len();
        assert_eq!(all, FAMILIES.iter().map(|f| (f.scenes)().len()).sum::<usize>());
        assert!(resolve("no-such-scene").is_err());
    }
}
