//! Text for the interface's font, which holds only ASCII: units' symbols, degrees, dots, superscripts and signs
//! written out in plain characters, and a number that rounds to zero shown without its sign.

/// The characters the font lacks that readings use, each with what it is written as.
const SPELT: [(&str, &str); 23] = [
    (" °C", " C"),
    ("°C", " C"),
    ("°", " deg"),
    ("Ω", " ohm"),
    ("·", " "),
    ("²", "2"),
    ("³", "3"),
    ("×", "x"),
    ("−", "-"),
    ("–", "-"),
    ("—", "-"),
    ("µ", "u"),
    ("μ", "u"),
    ("±", "+/-"),
    ("≤", "<="),
    ("≥", ">="),
    ("≈", "about "),
    ("λ", "lambda"),
    ("₂", "2"),
    ("½", " 1/2"),
    ("→", "->"),
    ("’", "'"),
    ("…", "..."),
];

/// `s` spelt in the characters the interface's font has (the table above), any other character outside ASCII as `?`,
/// and "-0.00" as "0.00", so a value at rest does not flicker a sign.
#[must_use]
pub fn ascii(s: &str) -> String {
    let mut out = s.to_owned();
    for (from, to) in SPELT {
        if out.contains(from) {
            out = out.replace(from, to);
        }
    }
    let out: String = out.chars().map(|c| if c.is_ascii() { c } else { '?' }).collect();
    unsigned_zeros(&out)
}

/// What a state is called in a program, as words: `OverCurrent` reads "over current".
#[must_use]
pub fn words(name: impl core::fmt::Debug) -> String {
    let mut out = String::new();
    for c in format!("{name:?}").chars() {
        if c.is_uppercase() && !out.is_empty() {
            out.push(' ');
        }
        out.extend(c.to_lowercase());
    }
    out
}

/// Drops the sign of a number that rounds to zero ("-0.00" reads "0.00").
fn unsigned_zeros(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    let mut rest = s;
    while let Some(at) = rest.find('-') {
        let (head, tail) = rest.split_at(at);
        out.push_str(head);
        let after = tail.get(1..).unwrap_or("");
        let number: String = after.chars().take_while(|c| c.is_ascii_digit() || *c == '.').collect();
        let zero = !number.is_empty() && number.starts_with('0') && number.chars().all(|c| c == '0' || c == '.');
        if !zero {
            out.push('-');
        }
        rest = after;
    }
    out.push_str(rest);
    out
}
