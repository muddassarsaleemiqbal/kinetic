//! The build stamp, as the game's (`apps/kinetic/build.rs`): the commit the forge was built from, whether the tree
//! had changes, and the commit's time, written into every report and crash report.

use std::process::Command;

fn git(args: &[&str]) -> String {
    Command::new("git")
        .args(args)
        .output()
        .ok()
        .filter(|o| o.status.success())
        .map(|o| String::from_utf8_lossy(&o.stdout).trim().to_owned())
        .unwrap_or_default()
}

fn main() {
    let hash = git(&["rev-parse", "--short=8", "HEAD"]);
    let when = git(&["log", "-1", "--format=%cd", "--date=format:%Y-%m-%d %H:%M"]);
    let dirty = if git(&["status", "--porcelain", "--untracked-files=no"]).is_empty() { "" } else { "+changes" };
    let stamp = if hash.is_empty() { "unversioned".to_owned() } else { format!("{hash}{dirty} {when}") };
    println!("cargo:rustc-env=KINETIC_STAMP={stamp}");
    println!("cargo:rerun-if-changed=../../.git/HEAD");
    println!("cargo:rerun-if-changed=../../.git/index");
}
