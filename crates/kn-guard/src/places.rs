//! The placing check (`docs/design/look-stability.md`, MS-1): only `kn-shell`'s stage turns a place in the world into
//! the renderer's single precision. In the crates that draw, a pose's position is never narrowed by hand and no
//! `Transform` is written: a thing is given a `Placed`. Narrowed too soon, a lab shook as the camera moved 60 km from the
//! world's origin (`docs/decisions.md`, roadmap 1.43).

use std::path::Path;

/// The one file that may.
const STAGE: &str = "crates/kn-shell/src/stage.rs";

/// What is wrong with a line of code in a crate that draws, if anything.
fn wrong(line: &str) -> Option<&'static str> {
    let code = line.split("//").next().unwrap_or_default();
    let narrowed = code.find("position").and_then(|at| code.get(at..)).is_some_and(|rest| {
        let end = rest.find([',', ';', '-']).unwrap_or(rest.len());
        rest.get(..end).is_some_and(|r| r.contains(".as_vec3()"))
    });
    if narrowed {
        Some("narrows a position to single precision")
    } else if code.contains("&mut Transform") || code.contains("translation =") || code.contains("translation +=") {
        Some("writes a Transform")
    } else {
        None
    }
}

fn walk(dir: &Path, found: &mut Vec<String>, root: &Path) -> usize {
    let mut files = 0;
    let Ok(entries) = std::fs::read_dir(dir) else { return 0 };
    for entry in entries.flatten() {
        let path = entry.path();
        if path.is_dir() {
            files += walk(&path, found, root);
            continue;
        }
        let name = path.strip_prefix(root).unwrap_or(&path).to_string_lossy().replace('\\', "/");
        if !name.ends_with(".rs") || name == STAGE {
            continue;
        }
        let Ok(text) = std::fs::read_to_string(&path) else { continue };
        files += 1;
        for (n, line) in text.lines().enumerate() {
            if let Some(what) = wrong(line) {
                found.push(format!("{name}:{} {what}: {}", n + 1, line.trim()));
            }
        }
    }
    files
}

#[test]
fn only_the_stage_places_things() {
    let root = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../.."));
    let (mut found, mut files) = (Vec::new(), 0);
    for entry in std::fs::read_dir(root.join("crates")).expect("the crates").flatten() {
        let name = entry.file_name().to_string_lossy().into_owned();
        if name.starts_with("kn-lab-") || name == "kn-shell" {
            files += walk(&entry.path().join("src"), &mut found, root);
        }
    }
    assert!(files > 50, "only {files} files found");
    assert!(found.is_empty(), "give it a kn_shell::Placed instead:\n{}", found.join("\n"));
}

#[test]
fn it_knows_a_stray_when_it_sees_one() {
    assert!(wrong("t.translation = pose.position.as_vec3();").is_some());
    assert!(wrong("let p = world.pose(b)?.position.as_vec3();").is_some());
    assert!(wrong("mut drawn: Query<(&Drawn, &mut Transform)>,").is_some());
    assert!(wrong("let off = (pose.position - corner).as_vec3(); // from its own corner").is_none());
    assert!(wrong("Placed::of(&pose).scaled(size.as_vec3())").is_none());
}
