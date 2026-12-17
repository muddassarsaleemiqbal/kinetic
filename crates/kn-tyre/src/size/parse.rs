//! Size designations. The forms read:
//!
//! - metric (ISO 4000-1, ISO 4209, ETRTO agricultural): `[P|LT|ST|T|IF|VF]205/55R16 91V`, `305/30ZR21`,
//!   `LT275/65R18 123/120S`, `385/65R22.5 160K`, `650/65R38 157D`, `215/65R16C 109/107T`;
//! - metric without a series: `185R14C` (ISO 4209's light-truck 82 series);
//! - inch widths (TRA off-the-road and aircraft): `23.5R25 **`, `14.00R25`, `6.00-6 6PR`;
//! - aircraft three-part (TRA): `H44.5x16.5-21 28PR`.
//!
//! `R` is radial; `-`, `B` and `D` are bias-ply. The service description gives one load index or a single/dual pair,
//! a speed symbol, a ply rating (`6PR`) or a star rating (`**`).

use kn_units::{Meters, MetersPerSecond};

use super::index::speed_symbol;
use crate::patch::Construction;

const INCH: f64 = 0.0254;

/// A designation's prefix.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Prefix {
    /// None, or `P` (P-metric passenger).
    #[default]
    None,
    /// `LT`: light truck.
    LightTruck,
    /// `ST`: special trailer.
    Trailer,
    /// `T`: temporary spare.
    Temporary,
    /// `IF`: improved flexion, 20 % less pressure for the same load.
    ImprovedFlexion,
    /// `VF`: very high flexion, 40 % less.
    VeryHighFlexion,
}

/// A parsed size designation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Designation {
    /// The prefix.
    pub prefix: Prefix,
    /// The nominal section width.
    pub width: Meters,
    /// Whether the width was written in inches.
    pub inch: bool,
    /// The aspect ratio (series over 100), where written.
    pub aspect: Option<f64>,
    /// The overall diameter, for an aircraft three-part size.
    pub outer: Option<Meters>,
    /// Radial or bias-ply.
    pub construction: Construction,
    /// The rim's diameter in inches.
    pub rim: f64,
    /// `C`: a commercial (light-truck) tyre.
    pub commercial: bool,
    /// `ZR`: rated past 240 km/h.
    pub high_speed: bool,
    /// The load indices, single then dual.
    pub load: [Option<u16>; 2],
    /// The speed symbol's speed.
    pub speed: Option<MetersPerSecond>,
    /// The ply rating.
    pub plies: Option<u8>,
    /// The star rating (off-the-road radials).
    pub stars: u8,
}

/// A number with an optional decimal part, as written.
fn number(s: &str) -> Option<f64> {
    if s.is_empty() || !s.bytes().all(|b| b.is_ascii_digit() || b == b'.') {
        return None;
    }
    s.parse::<f64>().ok().filter(|v| v.is_finite() && *v > 0.0)
}

/// Splits `s` at its prefix letters.
fn prefix(s: &str) -> (Prefix, &str) {
    for (tag, p) in [
        ("LT", Prefix::LightTruck),
        ("ST", Prefix::Trailer),
        ("IF", Prefix::ImprovedFlexion),
        ("VF", Prefix::VeryHighFlexion),
        ("P", Prefix::None),
        ("T", Prefix::Temporary),
    ] {
        if let Some(rest) = s.strip_prefix(tag)
            && rest.bytes().next().is_some_and(|b| b.is_ascii_digit())
        {
            return (p, rest);
        }
    }
    (Prefix::None, s)
}

impl Designation {
    /// Reads a designation; `None` if it is not one of the forms above.
    #[must_use]
    pub fn parse(text: &str) -> Option<Self> {
        let mut words = text.split_whitespace();
        let size = words.next()?.to_ascii_uppercase().replace('×', "X");
        let mut d = Self::size(&size)?;
        for word in words {
            d.service(&word.to_ascii_uppercase());
        }
        Some(d)
    }

    /// The size itself.
    fn size(size: &str) -> Option<Self> {
        let (prefix, body) = prefix(size);
        let blank = Self {
            prefix,
            width: Meters::new(0.0),
            inch: false,
            aspect: None,
            outer: None,
            construction: Construction::Radial,
            rim: 0.0,
            commercial: false,
            high_speed: false,
            load: [None, None],
            speed: None,
            plies: None,
            stars: 0,
        };
        // Aircraft three-part: H{OD}X{W}-{rim} or H{OD}X{W}R{rim}.
        if let Some(rest) = size.strip_prefix('H').filter(|r| r.bytes().next().is_some_and(|b| b.is_ascii_digit())) {
            let (od, rest) = rest.split_once('X')?;
            let (w, rim, construction) = Self::split_construction(rest)?;
            let (w, od, rim) = (number(w)?, number(od)?, number(rim)?);
            return Some(Self {
                prefix: Prefix::None,
                width: Meters::new(w * INCH),
                inch: true,
                outer: Some(Meters::new(od * INCH)),
                construction,
                rim,
                ..blank
            });
        }
        let (front, rim, construction) = Self::split_construction(body)?;
        let high_speed = front.ends_with('Z');
        let front = front.strip_suffix('Z').unwrap_or(front);
        let (rim, commercial) = match rim.strip_suffix('C') {
            Some(r) => (r, true),
            None => (rim, false),
        };
        let rim = number(rim)?;
        let (width, aspect) = match front.split_once('/') {
            Some((w, a)) => (number(w)?, Some(number(a)? / 100.0)),
            None => (number(front)?, None),
        };
        let inch = front.contains('.') || width < 100.0;
        let width = if inch { width * INCH } else { width * 1e-3 };
        Some(Self { width: Meters::new(width), inch, aspect, construction, rim, commercial, high_speed, ..blank })
    }

    /// Splits `{front}{R|-|B|D}{rim}` at its construction letter.
    fn split_construction(s: &str) -> Option<(&str, &str, Construction)> {
        let at = s.find(['R', '-', 'B', 'D'])?;
        let mark = s.get(at..=at)?;
        let construction = if mark == "R" { Construction::Radial } else { Construction::Bias };
        Some((s.get(..at)?, s.get(at + 1..)?, construction))
    }

    /// One word of the service description.
    fn service(&mut self, word: &str) {
        if !word.is_empty() && word.bytes().all(|b| b == b'*') {
            self.stars = u8::try_from(word.len()).unwrap_or(0);
            return;
        }
        if let Some(plies) = word.strip_suffix("PR") {
            self.plies = plies.parse().ok();
            return;
        }
        let digits = word.find(|c: char| !(c.is_ascii_digit() || c == '/')).unwrap_or(word.len());
        let (indices, symbol) = (word.get(..digits).unwrap_or(""), word.get(digits..).unwrap_or(""));
        if indices.is_empty() {
            return;
        }
        let mut it = indices.split('/').map(|i| i.parse::<u16>().ok());
        self.load = [it.next().flatten(), it.next().flatten()];
        self.speed = speed_symbol(symbol);
    }
}
