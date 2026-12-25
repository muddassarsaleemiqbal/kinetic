//! The list of what the labs show, as `kinetic --benches` prints it: which keys a person presses to open each bench.

use serde::{Deserialize, Serialize};

/// One bench of a lab, a station of it or a scene: what it is and the keys, pressed one after another from the lab's
/// opening, that show it.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Bench {
    /// The lab's name, as `--lab` takes it.
    pub lab: String,
    /// The bench's own name, unique in its lab: letters, digits and dashes.
    pub name: String,
    /// The keys, by their physical names (`"Digit3"`, `"Tab"`).
    pub keys: Vec<String>,
    /// The fault planted on it on purpose, if one is, by the name the flicker test reports it under: that test is
    /// itself tested by finding this one, and nothing else, here.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub plant: Option<String>,
    /// Whether something wide on it turns farther between two pictures than it is wide, slowly enough to be seen as the bars or
    /// blades it has, or things go past its camera so: while it runs, each place they pass shows them for one frame, as a mesh that
    /// flickers would.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub sweeps: bool,
}

impl Bench {
    /// The bench `name`, shown by `keys`; its lab is filled in by the list ([`listed`]).
    #[must_use]
    pub fn new(name: impl Into<String>, keys: &[&str]) -> Self {
        Self { name: slug(&name.into()), keys: keys.iter().map(|k| (*k).to_owned()).collect(), ..Self::default() }
    }

    /// The scenes `names` of bench key `digit`, each one more press of `Tab` from the first.
    pub fn stations<N: Into<String>>(digit: &str, names: impl IntoIterator<Item = N>) -> Vec<Self> {
        let mut keys = vec![digit.to_owned()];
        let mut out = Vec::new();
        for name in names {
            out.push(Self { name: slug(&name.into()), keys: keys.clone(), ..Self::default() });
            keys.push("Tab".to_owned());
        }
        out
    }

    /// The same bench with `fault` planted on it.
    #[must_use]
    pub fn planted(mut self, fault: &str) -> Self {
        self.plant = Some(fault.to_owned());
        self
    }

    /// The same bench, which [`Self::sweeps`].
    #[must_use]
    pub fn sweeping(mut self) -> Self {
        self.sweeps = true;
        self
    }
}

/// `name` in small letters, digits and single dashes, fit for a file's name.
fn slug(name: &str) -> String {
    name.split(|c: char| !c.is_ascii_alphanumeric())
        .filter(|part| !part.is_empty())
        .map(str::to_ascii_lowercase)
        .collect::<Vec<_>>()
        .join("-")
}

/// Everything a key steps round, from `first` to the one before it comes back to it: a lab's stations, in the order
/// `Tab` shows them.
pub fn round<T: Copy + PartialEq>(first: T, next: impl Fn(T) -> T) -> Vec<T> {
    let mut out = vec![first];
    let mut now = next(first);
    while !out.contains(&now) {
        out.push(now);
        now = next(now);
    }
    out
}

/// `benches` as those of `lab`.
#[must_use]
pub fn listed(lab: &str, benches: Vec<Bench>) -> Vec<Bench> {
    benches.into_iter().map(|b| Bench { lab: lab.to_owned(), ..b }).collect()
}
