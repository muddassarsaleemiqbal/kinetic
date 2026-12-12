//! The lint check: every crate inherits the workspace's lint table (`[lints] workspace = true`), or, for an audited
//! `unsafe` boundary crate that must deny `unsafe_code` rather than forbid it (CLAUDE.md rule 4), copies it with that
//! one difference. A lint added to the workspace later must not skip the one crate that most needs it (the round 17
//! review, finding 11).

use std::collections::BTreeMap;
use std::path::Path;

/// The crates allowed their own table, and the one entry each may differ in.
const BOUNDARY: [&str; 2] = ["kn-platform-mac", "kn-luau"];

/// The `key = value` lines of each `[section]` of a manifest, by section.
fn sections(text: &str) -> BTreeMap<String, BTreeMap<String, String>> {
    let mut out: BTreeMap<String, BTreeMap<String, String>> = BTreeMap::new();
    let mut at = String::new();
    for line in text.lines().map(str::trim) {
        if let Some(name) = line.strip_prefix('[').and_then(|l| l.strip_suffix(']')) {
            name.clone_into(&mut at);
            out.entry(at.clone()).or_default();
        } else if let Some((key, value)) = line.split_once('=').filter(|_| !line.starts_with('#')) {
            out.entry(at.clone()).or_default().insert(key.trim().to_owned(), value.trim().to_owned());
        }
    }
    out
}

#[test]
fn every_crate_takes_the_workspace_lints() {
    let root = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../.."));
    let workspace = sections(&std::fs::read_to_string(root.join("Cargo.toml")).expect("the workspace manifest"));
    let mut checked = 0;
    for dir in ["crates", "apps"] {
        let Ok(entries) = std::fs::read_dir(root.join(dir)) else { continue };
        for entry in entries.flatten() {
            let Ok(text) = std::fs::read_to_string(entry.path().join("Cargo.toml")) else { continue };
            let name = entry.file_name().to_string_lossy().into_owned();
            let own = sections(&text);
            checked += 1;
            if own.get("lints").and_then(|l| l.get("workspace")).is_some_and(|v| v == "true") {
                continue;
            }
            assert!(BOUNDARY.contains(&name.as_str()), "{name} does not inherit the workspace's lints");
            for kind in ["rust", "clippy"] {
                let mut want = workspace.get(&format!("workspace.lints.{kind}")).cloned().unwrap_or_default();
                if kind == "rust" {
                    want.insert("unsafe_code".to_owned(), "\"deny\"".to_owned());
                }
                let have = own.get(&format!("lints.{kind}")).cloned().unwrap_or_default();
                assert_eq!(have, want, "{name}'s [lints.{kind}] is not the workspace's (but unsafe_code denied)");
            }
        }
    }
    assert!(checked > 20, "only {checked} manifests found");
}
