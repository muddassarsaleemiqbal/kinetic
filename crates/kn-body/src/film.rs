//! What lies on a body's surface, and the friction of two bodies through it: rain, ice, grease
//! (`docs/design/consistency.md` §2, "per-pair materials").
//!
//! Dry, a pair's friction is the geometric mean of its materials' own. A film takes it from there by which kinds of
//! surface meet:
//!
//! - **Wet** and **greased** surfaces keep a share of the dry friction: the middle of each range of the VDI 2700 table for
//!   loads on a truck's bed (GDV, *Container Handbook*, section 4.4.5, Table 2), wood on wood 0.35 dry, 0.225 wet, 0.10
//!   greasy, metal on wood 0.35, 0.225, 0.06, metal on metal 0.175, 0.15, 0.055; rubber on concrete 0.725 dry and 0.60 wet
//!   (*Engineering ToolBox*, "Friction coefficients"). A mineral's rough face is taken as a metal's, and greased rubber as
//!   greased metal: estimates, no source found.
//! - **Iced**, the friction is what slides on ice, whatever is under it: steel 0.03, wood 0.05 and ice itself 0.1 at 0 °C
//!   (*Engineering ToolBox*), tyres 0.1 (*Container Handbook*, Table 1d); a mineral is taken as ice is, an estimate. Colder
//!   ice grips more (ice on ice 0.3 at −12 °C), which is not read.

use crate::Material;

/// What lies on a body's surface, each the share of it covered, from 0 to 1.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Film {
    /// Water.
    pub wet: f64,
    /// Oil or grease.
    pub greased: f64,
    /// Ice, whatever lies under it.
    pub iced: f64,
}

/// The kinds of surface the measured pairs are known by.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    Metal,
    Mineral,
    Wood,
    Rubber,
}

impl Kind {
    /// By stiffness, which tells them apart with decades between (Ashby, *Materials Selection in Mechanical Design*, 4th
    /// ed., figure 4.3: elastomers under 0.1 GPa, woods to 20 GPa, concrete and stone to 45 GPa or so, and past it metals).
    fn of(m: &Material) -> Self {
        let e = m.youngs_modulus.value();
        if e < 1e9 {
            Self::Rubber
        } else if e < 20e9 {
            Self::Wood
        } else if e < 45e9 {
            Self::Mineral
        } else {
            Self::Metal
        }
    }

    /// Its friction sliding on ice.
    fn on_ice(self) -> f64 {
        match self {
            Self::Metal => 0.03,
            Self::Wood => 0.05,
            Self::Mineral | Self::Rubber => 0.1,
        }
    }
}

/// The shares of a pair's dry friction left wet and greased.
fn left(a: Kind, b: Kind) -> [f64; 2] {
    match (a, b) {
        (Kind::Rubber, _) | (_, Kind::Rubber) => [0.60 / 0.725, 0.055 / 0.175],
        (Kind::Wood, Kind::Wood) => [0.225 / 0.35, 0.10 / 0.35],
        (Kind::Wood, _) | (_, Kind::Wood) => [0.225 / 0.35, 0.06 / 0.35],
        _ => [0.15 / 0.175, 0.055 / 0.175],
    }
}

impl Film {
    /// Nothing on it.
    pub const DRY: Self = Self { wet: 0.0, greased: 0.0, iced: 0.0 };
    /// Wet all over.
    pub const WET: Self = Self { wet: 1.0, ..Self::DRY };
    /// Greased all over.
    pub const GREASED: Self = Self { greased: 1.0, ..Self::DRY };
    /// Iced all over.
    pub const ICED: Self = Self { iced: 1.0, ..Self::DRY };

    /// Whether each share is a number from 0 to 1.
    #[must_use]
    pub fn is_valid(&self) -> bool {
        [self.wet, self.greased, self.iced].iter().all(|s| (0.0..=1.0).contains(s))
    }
}

/// The friction of two bodies of these materials with these films on them.
#[must_use]
pub fn friction((a, on_a): (&Material, &Film), (b, on_b): (&Material, &Film)) -> f64 {
    let dry = (a.friction * b.friction).sqrt();
    if *on_a == Film::DRY && *on_b == Film::DRY {
        return dry;
    }
    let (ka, kb) = (Kind::of(a), Kind::of(b));
    let [wet, greased] = left(ka, kb);
    let toward = |from: f64, to: f64, share: f64| from * (1.0 - share) + kn_math::det::min(from, to) * share;
    let most = kn_math::det::max;
    let mu = toward(dry, dry * wet, most(on_a.wet, on_b.wet));
    let mu = toward(mu, dry * greased, most(on_a.greased, on_b.greased));
    // On a's ice slides b, and b's ice on a.
    toward(toward(mu, kb.on_ice(), on_a.iced), ka.on_ice(), on_b.iced)
}

#[cfg(test)]
mod tests {
    use super::*;

    const ALL: [Material; 5] =
        [Material::STEEL, Material::ALUMINIUM, Material::CONCRETE, Material::RUBBER, Material::WOOD];

    /// The materials are read as what they are, dry pairs as they always were, and every film leaves less grip than none,
    /// the same whichever body it is on, ice the least and more of it less.
    #[test]
    fn each_film_takes_grip_away() {
        assert_eq!(ALL.map(|m| Kind::of(&m)), [Kind::Metal, Kind::Metal, Kind::Mineral, Kind::Rubber, Kind::Wood]);
        for a in ALL {
            for b in ALL {
                let of = |x: Film, y: Film| friction((&a, &x), (&b, &y));
                let dry = of(Film::DRY, Film::DRY);
                assert_eq!(dry.to_bits(), (a.friction * b.friction).sqrt().to_bits());
                let (wet, greased, iced) =
                    (of(Film::WET, Film::DRY), of(Film::GREASED, Film::DRY), of(Film::ICED, Film::DRY));
                assert!(wet < dry && greased < wet && iced <= 0.1, "{dry} {wet} {greased} {iced}");
                assert!((of(Film::DRY, Film::WET) - wet).abs() < 1e-15);
                let half = of(Film { iced: 0.5, ..Film::WET }, Film::DRY);
                assert!(iced < half && half < wet, "{iced} {half} {wet}");
            }
        }
        // A steel crate on a steel bed, a wooden one and a tyre, iced.
        let on_ice = |m: Material| friction((&Material::STEEL, &Film::ICED), (&m, &Film::DRY));
        assert_eq!([Material::STEEL, Material::WOOD, Material::RUBBER].map(on_ice), [0.03, 0.05, 0.1]);
    }
}
