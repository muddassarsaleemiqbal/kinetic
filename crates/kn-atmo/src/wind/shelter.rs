//! Shelter behind walls, hedges and buildings (§3.3, item 2), by the windbreak law of Raine and Stevenson ("Wind
//! protection by model fences in a simulated atmospheric boundary layer", J. Industrial Aerodynamics 2, 1977) in
//! §3.3's form: `S = 1 − (1 − η) e^(−x / 3.5 H) max(0, 1 − z / 1.3 H)`, up to `8 H` downwind; `η` ≈ 0.15 for a solid
//! wall and 0.40 for a porous hedge. Inside a closed building the air is still, and an open door lets the wind in in
//! proportion.

use kn_math::DVec3;
use kn_units::Meters;

/// How far downwind, in wall heights, the shelter reaches (§3.3).
const REACH: f64 = 8.0;
/// The e-folding distance of the shelter, in wall heights.
const DECAY: f64 = 3.5;
/// How high the shelter reaches, in wall heights.
const TOP: f64 = 1.3;

/// The windbreak factor `x_lee` downwind of a wall `height` high, at `z_agl`, for a wall passing `eta` of the wind.
#[must_use]
pub fn windbreak(x_lee: Meters, z_agl: Meters, height: Meters, eta: f64) -> f64 {
    let (x, h) = (x_lee.value(), height.value());
    if h <= 0.0 || x < 0.0 || x > REACH * h {
        return 1.0;
    }
    let depth = kn_math::det::max(0.0, 1.0 - kn_math::det::max(z_agl.value(), 0.0) / (TOP * h));
    1.0 - (1.0 - kn_math::det::clamp(eta, 0.0, 1.0)) * kn_math::det::exp(-x / (DECAY * h)) * depth
}

/// A building, wall or hedge standing on the ground: a box turned `yaw` about the vertical (§3.3).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ShelterBox {
    /// The centre of its footprint at ground level (`y` is the ground).
    pub base: DVec3,
    /// Half its length along its own x and half its width along its own z, m.
    pub half_length: Meters,
    /// Half its width.
    pub half_width: Meters,
    /// Its height above the ground.
    pub height: Meters,
    /// Its turn about the vertical, radians, from world x toward world z.
    pub yaw: f64,
    /// The share of the wind it passes: 0.15 a solid wall, 0.40 a hedge.
    pub eta: f64,
    /// The share of its wall area open to the wind (doors): 0 closed, 1 open; inside, the wind is this share.
    pub open: f64,
}

impl ShelterBox {
    /// The shelter factor at `point` (height `z_agl` above its ground) in a wind blowing along `wind` (horizontal).
    #[must_use]
    pub fn factor(&self, point: DVec3, z_agl: Meters, wind: DVec3) -> f64 {
        let speed = kn_math::det::hypot(wind.x, wind.z);
        let (s, c) = kn_math::det::sin_cos(self.yaw);
        let (ax, az) = (DVec3::new(c, 0.0, s), DVec3::new(-s, 0.0, c));
        let d = point - self.base;
        let (lx, lz) = (d.dot(ax), d.dot(az));
        let (hl, hw, h) = (self.half_length.value(), self.half_width.value(), self.height.value());
        if lx.abs() <= hl && lz.abs() <= hw && d.y <= h {
            return kn_math::det::clamp(self.open, 0.0, 1.0);
        }
        if speed <= 0.0 {
            return 1.0;
        }
        let (along, across) =
            (DVec3::new(wind.x / speed, 0.0, wind.z / speed), DVec3::new(-wind.z / speed, 0.0, wind.x / speed));
        // The footprint's reach along and across the wind: the corners' projections.
        let reach = |dir: DVec3| hl * ax.dot(dir).abs() + hw * az.dot(dir).abs();
        if d.dot(across).abs() > reach(across) {
            return 1.0;
        }
        windbreak(Meters::new(d.dot(along) - reach(along)), z_agl, self.height, self.eta)
    }
}

/// The shelter at `point` from every box: the deepest one's, so the result does not hang on the boxes' order.
#[must_use]
pub fn shelter(boxes: &[ShelterBox], point: DVec3, z_agl: Meters, wind: DVec3) -> f64 {
    boxes.iter().fold(1.0, |s, b| kn_math::det::min(s, b.factor(point, z_agl, wind)))
}
