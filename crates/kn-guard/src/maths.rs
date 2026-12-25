//! The maths check (`docs/decisions.md` §1512): what is simulated takes its sines, roots and powers from `kn_math::det` or
//! `libm`, never from `f64`'s own methods, which call each platform's maths library and differ between them in the last
//! bit. Tests may use them, and so may the labs and `kn-shell`, which only draw.

use std::path::Path;

/// The methods of `f64` that go to the platform's library. `sqrt`, `mul_add` and the roundings are exact by IEEE 754.
const LOOSE: [&str; 24] = [
    "sin", "cos", "tan", "sin_cos", "asin", "acos", "atan", "atan2", "sinh", "cosh", "tanh", "asinh", "acosh", "atanh",
    "exp", "exp2", "exp_m1", "ln", "ln_1p", "log2", "log10", "powf", "cbrt", "hypot",
];

/// Whether a line calls one of them.
fn loose(line: &str) -> bool {
    let code = line.split("//").next().unwrap_or_default();
    let called = |rest: &str| {
        let name = rest.split(|c: char| !(c.is_ascii_alphanumeric() || c == '_')).next().unwrap_or_default();
        LOOSE.contains(&name).then(|| rest.get(name.len()..).unwrap_or_default().to_owned())
    };
    let method = code.split('.').skip(1).any(|rest| called(rest).is_some_and(|after| after.starts_with('(')));
    let path = code.split("f64::").skip(1).any(|rest| called(rest).is_some());
    method || path
}

/// The name of the module a line declares, and whether it stands in a file of its own.
fn module(code: &str) -> Option<(&str, bool)> {
    let at = code.strip_prefix("mod ").or_else(|| {
        let public = code.strip_prefix("pub")?;
        public.split_once("mod ").filter(|(before, _)| !before.contains(['=', ':'])).map(|(_, name)| name)
    })?;
    at.strip_suffix(';').map(|n| (n, true)).or_else(|| at.strip_suffix(" {").map(|n| (n, false)))
}

/// Goes through the file `at` and the modules it declares, but for those of the tests: what it finds, and the files read.
fn walk(at: &Path, found: &mut Vec<String>) -> usize {
    let Ok(text) = std::fs::read_to_string(at) else { return 0 };
    let dir = at.parent().unwrap_or(at);
    let under = if at.ends_with("src/lib.rs") { dir.to_path_buf() } else { at.with_extension("") };
    let (mut files, mut test) = (1, false);
    let mut lines = text.lines().enumerate();
    while let Some((n, line)) = lines.next() {
        let code = line.trim();
        if code == "#[cfg(test)]" {
            test = true;
        } else if test && (code.starts_with("#[") || code.starts_with("//")) {
            // Still what the next item is given.
        } else if test {
            // The item goes with its last line, which stands no deeper than its first.
            test = false;
            let close = format!("{}}}", line.split(code).next().unwrap_or_default());
            if !code.ends_with(';') && !code.ends_with('}') {
                lines.by_ref().find(|(_, l)| l.starts_with(&close));
            }
        } else if let Some((name, true)) = module(code) {
            files += walk(&under.join(format!("{name}.rs")), found);
        } else if loose(line) {
            found.push(format!("{}:{}: {code}", at.display(), n + 1));
        }
    }
    files
}

#[test]
fn what_is_simulated_never_asks_the_platform_for_a_sine() {
    let crates = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/.."));
    let (mut found, mut files) = (Vec::new(), 0);
    for entry in std::fs::read_dir(crates).expect("the crates").flatten() {
        let name = entry.file_name().to_string_lossy().into_owned();
        if !name.starts_with("kn-lab-") && name != "kn-shell" {
            files += walk(&entry.path().join("src/lib.rs"), &mut found);
        }
    }
    assert!(files > 1_500, "only {files} files read");
    assert!(found.is_empty(), "take it from kn_math::det or libm:\n{}", found.join("\n"));
}

#[test]
fn it_knows_a_platforms_method_when_it_sees_one() {
    for line in ["let n = vx.hypot(vy);", "x.iter().map(|a| f64::sin(*a))", "(a * b).cbrt()", "xs.map(f64::exp)"] {
        assert!(loose(line), "{line}");
    }
    for line in
        ["det::sin(x)", "libm::hypot(x, y)", "x.sqrt()", "self.exp", "a.sin_of(b)", "wooden.log()", "x // .sin()"]
    {
        assert!(!loose(line), "{line}");
    }
    assert_eq!(module("pub(crate) mod edge;"), Some(("edge", true)));
    assert_eq!(module("mod tests {"), Some(("tests", false)));
    assert_eq!(module("pub model: Model,"), None);
}
