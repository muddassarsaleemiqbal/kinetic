//! What a tree's wood and crown are, by species. The green wood of pine, spruce and birch and the crowns' shares are those of
//! the HWIND model of windthrow (H. Peltola and others, *Forest Ecology and Management* 111, 1999; its strengths from
//! G. M. Lavers, *The Strength Properties of Timbers*, 1969); oak's wood is white oak's green values in the *Wood Handbook* (Forest
//! Products Laboratory, FPL-GTR-282, 2021, table 5-3a), as is each species' work to its greatest load.

use kn_units::{KilogramsPerCubicMeter, Pascals};

/// A species of tree.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Species {
    /// Norway spruce.
    Spruce,
    /// Scots pine.
    Pine,
    /// Birch.
    Birch,
    /// Oak.
    Oak,
}

/// A species' wood, as it grows, and its crown.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wood {
    /// Its green stem's density, bark and water with it.
    pub density: KilogramsPerCubicMeter,
    /// Its green bending strength (modulus of rupture) and stiffness.
    pub strength: Pascals,
    /// That stiffness.
    pub stiffness: Pascals,
    /// The work a beam of it takes to its greatest load, J for each m³ of the whole beam: Sitka spruce's, loblolly pine's, yellow
    /// birch's and white oak's.
    pub work: f64,
    /// What a square metre of a split that runs up its grain takes, J, pulled straight apart, green: Scots pine's, wild cherry's for birch and English oak's, each
    /// the mean of a split along the rings and one along the rays (S. Özden, A. R. Ennos and M. E. G. V. Cattaneo, "Transverse fracture properties of green
    /// wood", *Forestry* 90, 2017). Spruce takes pine's, an estimate.
    pub splits: f64,
    /// The crown's share of the tree's height, and its mass over the stem's.
    pub crown: [f64; 2],
    /// The crown's widest over the stem's width at breast height: forest trees' crowns are some 14 times it on conifers and
    /// 18 on broadleaves (estimates), and an oak grown in the open's more.
    pub spread: f64,
    /// Its drag coefficient on its frontal area before that folds up. Oak's is birch's.
    pub drag: f64,
    /// Whether its crown is a cone; others are near enough ellipsoids.
    pub cone: bool,
}

impl Species {
    /// Every species.
    pub const ALL: [Self; 4] = [Self::Spruce, Self::Pine, Self::Birch, Self::Oak];

    /// Its name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Spruce => "Norway spruce",
            Self::Pine => "Scots pine",
            Self::Birch => "birch",
            Self::Oak => "oak",
        }
    }

    /// Its wood and crown.
    #[must_use]
    pub fn wood(self) -> Wood {
        let of = |[density, strength, stiffness]: [f64; 3],
                  [work, splits]: [f64; 2],
                  crown,
                  [spread, drag]: [f64; 2],
                  cone| Wood {
            density: KilogramsPerCubicMeter::new(density),
            strength: Pascals::new(strength),
            stiffness: Pascals::new(stiffness),
            work,
            splits,
            crown,
            spread,
            drag,
            cone,
        };
        match self {
            Self::Spruce => of([800.0, 30.6e6, 6.3e9], [43e3, 227.0], [0.76, 0.5], [14.0, 0.35], true),
            Self::Pine => of([850.0, 39.1e6, 7.0e9], [57e3, 227.0], [0.42, 0.3], [14.0, 0.29], false),
            Self::Birch => of([900.0, 53.6e6, 9.9e9], [111e3, 417.0], [0.50, 0.3], [18.0, 0.29], false),
            Self::Oak => of([1_050.0, 57.0e6, 8.6e9], [80e3, 784.0], [0.50, 0.3], [18.0, 0.29], false),
        }
    }
}
