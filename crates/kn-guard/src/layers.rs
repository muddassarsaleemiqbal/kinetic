//! The layering check: `layers.txt` against the workspace's manifests, as `cargo metadata --no-deps` reads them.

use std::collections::{BTreeMap, BTreeSet};
use std::process::Command;

use serde_json::Value;

/// A group of crates and what it may use.
struct Group {
    uses: BTreeSet<String>,
    bevy: bool,
}

/// The layer table: the groups, and each crate's group and rank.
struct Table {
    groups: BTreeMap<String, Group>,
    crates: BTreeMap<String, (String, u32)>,
}

fn table() -> Table {
    let mut t = Table { groups: BTreeMap::new(), crates: BTreeMap::new() };
    for line in include_str!("../layers.txt").lines().map(str::trim) {
        let words: Vec<&str> = line.split_whitespace().collect();
        match words.as_slice() {
            [] => {}
            [first, ..] if first.starts_with('#') => {}
            ["group", name, "uses", rest @ ..] => {
                let bevy = rest.contains(&"bevy");
                let uses = rest.iter().filter(|w| **w != "bevy").map(|w| (*w).to_owned()).collect();
                t.groups.insert((*name).to_owned(), Group { uses, bevy });
            }
            [name, group, rank] => {
                let rank = rank.parse().unwrap_or_else(|_| panic!("layers.txt: {name}'s rank {rank} is not a number"));
                assert!(t.groups.contains_key(*group), "layers.txt: {name}'s group {group} is not defined");
                t.crates.insert((*name).to_owned(), ((*group).to_owned(), rank));
            }
            _ => panic!("layers.txt: cannot read `{line}`"),
        }
    }
    t
}

/// The workspace's own packages, without resolving third-party ones (fast, offline).
fn packages() -> Vec<Value> {
    let cargo = std::env::var("CARGO").unwrap_or_else(|_| "cargo".to_owned());
    let manifest = concat!(env!("CARGO_MANIFEST_DIR"), "/../../Cargo.toml");
    let out = Command::new(cargo)
        .args(["metadata", "--format-version", "1", "--no-deps", "--offline", "--manifest-path", manifest])
        .output()
        .expect("cargo metadata runs");
    assert!(out.status.success(), "cargo metadata failed: {}", String::from_utf8_lossy(&out.stderr));
    let metadata: Value = serde_json::from_slice(&out.stdout).expect("cargo metadata gives JSON");
    metadata["packages"].as_array().expect("cargo metadata lists packages").clone()
}

/// What breaks the table: a crate missing from it or listed but gone, an edge up or sideways, an edge to a group
/// its group may not use, and Bevy outside the groups allowed it. Also the number of workspace edges checked.
fn problems(t: &Table, packages: &[Value]) -> (Vec<String>, usize) {
    let mut out = Vec::new();
    let names: BTreeSet<&str> = packages.iter().filter_map(|p| p["name"].as_str()).collect();
    out.extend(names.iter().filter(|n| !t.crates.contains_key(**n)).map(|n| format!("{n} is not in layers.txt")));
    out.extend(
        t.crates.keys().filter(|n| !names.contains(n.as_str())).map(|n| format!("layers.txt lists {n}, not a crate")),
    );
    let mut edges = 0;
    for p in packages {
        let Some((name, (group, rank))) = p["name"].as_str().and_then(|n| t.crates.get_key_value(n)) else { continue };
        let allowed = &t.groups[group];
        for d in p["dependencies"].as_array().into_iter().flatten() {
            let dep = d["name"].as_str().unwrap_or_default();
            let kind = d["kind"].as_str().unwrap_or("normal");
            if dep == "bevy" || dep.starts_with("bevy_") {
                if !allowed.bevy {
                    out.push(format!(
                        "{name} ({group}) depends ({kind}) on {dep}: only the game and the apps use Bevy"
                    ));
                }
            } else if let Some((dep_group, dep_rank)) = t.crates.get(dep) {
                edges += 1;
                if dep_rank >= rank {
                    out.push(format!(
                        "{name} ({group} {rank}) depends ({kind}) on {dep} ({dep_group} {dep_rank}): not lower"
                    ));
                }
                if dep_group != group && !allowed.uses.contains(dep_group) {
                    out.push(format!("{name} ({group}) depends ({kind}) on {dep}: {group} may not use {dep_group}"));
                }
            }
        }
    }
    (out, edges)
}

#[test]
fn every_crate_depends_only_down_its_layers() {
    let (problems, edges) = problems(&table(), &packages());
    assert!(problems.is_empty(), "the layer table (crates/kn-guard/layers.txt) is broken:\n{}", problems.join("\n"));
    assert!(edges > 40, "only {edges} workspace edges were read: the check is reading nothing");
}
