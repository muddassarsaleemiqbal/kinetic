//! Where the stones lie: a function of the world's coordinates and a seed, so ground nobody digs holds them at no cost
//! and every machine finds the same ones.
//!
//! The stones come in classes, each up to √2 times the size of the last. For each the ground is divided into cubes just
//! wide enough to hold its largest at any turn, and a cube holds one or none, so no two of a class can touch; one that
//! would touch a stone of a larger class is not there. Whether a cube holds one, and the stone's size, shape, place and
//! turn, are drawn by the cube's own numbers ([`kn_math::noise::uniform`]). Sizes follow the fractal law of broken and ice-worn rock, `N(> D) ∝ D^−2.5`
//! (Turcotte, "Fractals and fragmentation", *J. Geophys. Res.* 91(B2), 1986, Table 1), between the least and the most
//! that are given: smaller ones are the soil's own gravel, and no machine meets them one by one.

use core::f64::consts::PI;

use kn_math::noise::uniform;
use kn_math::{DQuat, DVec3, det};
use kn_physics::Pose;
use kn_units::Meters;

use crate::cutter::{f64_of, whole};

/// The fractal dimension of the sizes.
const FRACTAL: f64 = 2.5;
/// A stone's three sides over its size, before their spread: a blocky cobble's.
const SIDES: [f64; 3] = [1.25, 0.8, 1.0];
/// How far each side may be from that, as a share.
const SPREAD: f64 = 0.2;

/// The stones one kind of ground holds.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Stones {
    /// The share of the ground's volume that is stones this size, 0 to 1.
    pub share: f64,
    /// The smallest and the largest, by the side of the cube each would make.
    pub sizes: [Meters; 2],
}

/// The span of a class of sizes.
const CLASS: f64 = core::f64::consts::SQRT_2;

/// Which stone: its class, and the cube of ground it lies in.
pub type StoneKey = (u8, [i64; 3]);

/// A stone in the ground, lying flat: a block `half` its sides, at `pose`, turned about the vertical only.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stone {
    /// Which it is.
    pub key: StoneKey,
    /// Half its sides, m, in its own frame; `y` is its height.
    pub half: DVec3,
    /// Where it lies.
    pub pose: Pose,
}

impl Stone {
    /// Its volume, m³.
    #[must_use]
    pub fn volume(&self) -> f64 {
        8.0 * self.half.x * self.half.y * self.half.z
    }

    /// The heights of its bottom and its top, m.
    #[must_use]
    pub fn span(&self) -> [f64; 2] {
        let y = self.pose.position.y;
        [y - self.half.y, y + self.half.y]
    }
}

/// The largest radius of a stone of size 1.
fn reach() -> f64 {
    let [a, b, c] = SIDES.map(|s| 0.5 * s * (1.0 + SPREAD));
    (a * a + b * b + c * c).sqrt()
        / kn_math::det::cbrt(SIDES[0] * SIDES[1] * SIDES[2] * ((1.0 - SPREAD) * (1.0 - SPREAD) * (1.0 - SPREAD)))
}

/// A class of the stones: its largest are at most [`CLASS`] times its smallest.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Class {
    /// Which, from the largest.
    of: u8,
    share: f64,
    /// Its smallest and largest, m.
    least: f64,
    most: f64,
}

impl Class {
    /// The side of the cubes its ground is divided into.
    fn cube(&self) -> f64 {
        2.0 * reach() * self.most
    }

    /// The mean of its stones' volumes, m³: `∫ D³ dN / N` for `N(> D) ∝ D^−2.5`.
    fn mean_volume(&self) -> f64 {
        let up = |p: f64| det::pow(self.most, p) - det::pow(self.least, p);
        let few = up(-FRACTAL);
        if few < 0.0 { FRACTAL / (3.0 - FRACTAL) * up(3.0 - FRACTAL) / -few } else { self.most * self.most * self.most }
    }

    /// The stone in cube `cube`, where it has one, by `seed`.
    fn stone(&self, seed: u64, key: [i64; 3]) -> Option<Stone> {
        let cube = self.cube();
        let [x, y, z] = key.map(|k| u64::from_ne_bytes(k.to_ne_bytes()));
        let draw = |channel: u64| uniform(seed ^ z.rotate_left(32), x, y, channel + 16 * u64::from(self.of));
        // At most one a cube: ground that asks for more is given that.
        if draw(0) >= self.share * cube * cube * cube / self.mean_volume() {
            return None;
        }
        let spread = 1.0 - det::pow(self.least / self.most, FRACTAL);
        let size = self.least * det::pow(1.0 - draw(1) * spread, -1.0 / FRACTAL);
        let [a, b, c] = SIDES;
        let side = |s: f64, channel: u64| s * (1.0 + SPREAD * (2.0 * draw(channel) - 1.0));
        let sides = DVec3::new(side(a, 2), side(b, 3), side(c, 4));
        let half = sides * (0.5 * size / kn_math::det::cbrt(sides.x * sides.y * sides.z));
        // Anywhere in its cube that it stays inside of at any turn.
        let free = cube - 2.0 * half.length();
        let at = |k: i64, channel: u64| f64_of(k) * cube + half.length() + free * draw(channel);
        let [kx, ky, kz] = key;
        let position = DVec3::new(at(kx, 5), at(ky, 6), at(kz, 7));
        let turn = 0.5 * PI * draw(8);
        let turn = DQuat::from_xyzw(0.0, det::sin(turn), 0.0, det::cos(turn));
        Some(Stone { key: (self.of, key), half, pose: Pose::new(position, turn) })
    }

    /// Its stones that reach between `lo` and `hi`.
    fn between(&self, seed: u64, lo: DVec3, hi: DVec3) -> impl Iterator<Item = Stone> {
        let cube = self.cube();
        let of = |v: f64| whole(v / cube);
        let [xs, ys, zs] = [of(lo.x)..=of(hi.x), of(lo.y)..=of(hi.y), of(lo.z)..=of(hi.z)];
        let keys = ys.flat_map(move |y| {
            let xs = xs.clone();
            zs.clone().flat_map(move |z| xs.clone().map(move |x| [x, y, z]))
        });
        let class = *self;
        keys.filter_map(move |key| class.stone(seed, key))
    }
}

impl Stones {
    /// The size of the largest stone, corner to corner, m.
    pub(super) fn widest(&self) -> f64 {
        2.0 * reach() * self.sizes[1].value()
    }

    /// Its classes, from the largest. Each has the share of the volume its sizes have of it: `∫ D³ dN ∝ D^0.5`.
    fn classes(&self) -> impl Iterator<Item = Class> {
        let [least, most] = self.sizes.map(Meters::value);
        let part = |d: f64| det::pow(d, 3.0 - FRACTAL);
        let all = part(most) - part(least);
        let share = self.share;
        let tops = (0u8..16).scan(most, move |top, of| {
            let class = (*top > least && least > 0.0).then_some((of, *top));
            *top /= CLASS;
            class
        });
        tops.map(move |(of, top)| {
            let bottom = det::max(top / CLASS, least);
            Class { of, share: share * (part(top) - part(bottom)) / all, least: bottom, most: top }
        })
    }

    /// The stones, by `seed`, whose cubes reach between `lo` and `hi`, the largest classes first.
    pub(super) fn between(&self, seed: u64, lo: DVec3, hi: DVec3) -> Vec<Stone> {
        let mut out = Vec::new();
        for class in self.classes() {
            out.extend(class.between(seed, lo, hi).filter(|s| !self.crowded(seed, class.of, s)));
        }
        out
    }

    /// Whether `stone`, of class `of`, would touch one of a larger class.
    fn crowded(&self, seed: u64, of: u8, stone: &Stone) -> bool {
        let (p, r) = (stone.pose.position, stone.half.length());
        self.classes().take(usize::from(of)).any(|larger| {
            let wide = DVec3::splat(r);
            larger.between(seed, p - wide, p + wide).any(|l| (l.pose.position - p).length() < r + l.half.length())
        })
    }
}
