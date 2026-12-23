//! Where the links alone put the wheel: the corner's arms as rigid lines on hard pivots, solved by their lengths. What the bench's bodies are held against.

use kn_math::{DMat3, DQuat, DVec3, det};

/// A corner's hard points, m, where it is built: `x` ahead, `y` up, `z` out.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Links {
    /// The lower arm's pivot in the middle between its bushes, the way its axis lies, and its ball on the knuckle.
    pub lower: [DVec3; 3],
    /// The upper arm's.
    pub upper: [DVec3; 3],
    /// The tie rod's end on the rack and its end on the knuckle.
    pub rod: [DVec3; 2],
    /// The wheel's middle, and its radius as it stands.
    pub wheel: DVec3,
    /// That radius.
    pub radius: f64,
}

/// How a wheel stands.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Stand {
    /// How far its middle is up, m.
    pub up: f64,
    /// Its camber, rad, its top outward; and its toe, rad, its front inward.
    pub camber: f64,
    /// Its toe.
    pub toe: f64,
    /// Where its lowest point is, m: how far ahead, and how far out.
    pub foot: [f64; 2],
}

/// How a wheel of radius `radius` stands with its middle at `middle` and its axle out along `axle`, built with its middle at `built`.
pub(super) fn stand(middle: DVec3, axle: DVec3, (built, radius): (DVec3, f64)) -> Stand {
    let ahead = DVec3::Y.cross(axle).normalize_or(DVec3::X);
    let down = (axle * axle.y - DVec3::Y).normalize_or(DVec3::NEG_Y);
    let foot = middle + down * radius;
    Stand {
        up: middle.y - built.y,
        camber: -det::asin(axle.y.clamp(-1.0, 1.0)),
        toe: -det::atan2(ahead.z, ahead.x),
        foot: [foot.x, foot.z],
    }
}

/// `p` turned by `angle` about the line through `at` along `axis`.
fn turned(p: DVec3, [at, axis]: [DVec3; 2], angle: f64) -> DVec3 {
    let axis = axis.normalize_or(DVec3::X);
    let half = 0.5 * angle;
    let v = axis * det::sin(half);
    at + DQuat::from_xyzw(v.x, v.y, v.z, det::cos(half)) * (p - at)
}

impl Links {
    /// The knuckle, as its turn and its lower ball's place, with the lower arm turned by `angle` and the rack slid out by `rack`, m.
    fn knuckle(&self, angle: f64, rack: f64) -> Option<(DMat3, DVec3)> {
        let ([low, along, ball], [high, over, top]) = (self.lower, self.upper);
        let l = turned(ball, [low, along], angle);
        // The upper arm turns until its ball is the knuckle's length from the lower one's.
        let (long, mut turn) = ((top - ball).length(), angle);
        let off = |turn: f64| (turned(top, [high, over], turn) - l).length() - long;
        for _ in 0..30 {
            let slope = (off(turn + 1e-6) - off(turn - 1e-6)) / 2e-6;
            if slope.abs() < 1e-9 {
                return None;
            }
            turn -= off(turn) / slope;
        }
        let u = turned(top, [high, over], turn);
        // The steering arm's end is its own way from both balls and the rod's length from the rack.
        let [inner, outer] = self.rod;
        let from = [l, u, inner + DVec3::Z * rack];
        let far = [(outer - ball).length(), (outer - top).length(), (outer - inner).length()];
        let mut end = outer + l - ball;
        for _ in 0..30 {
            let [a, b, c] = from.map(|p| end - p);
            let [ea, eb, ec] = [a.length() - far[0], b.length() - far[1], c.length() - far[2]];
            let rows = DMat3::from_cols(a / a.length(), b / b.length(), c / c.length()).transpose();
            if rows.determinant().abs() < 1e-9 {
                return None;
            }
            end -= rows.inverse() * DVec3::new(ea, eb, ec);
        }
        let frame = |l: DVec3, u: DVec3, e: DVec3| {
            let up = (u - l).normalize_or(DVec3::Y);
            let out = up.cross(e - l).normalize_or(DVec3::Z);
            DMat3::from_cols(up, out, up.cross(out))
        };
        Some((frame(l, u, end) * frame(ball, top, outer).transpose(), l))
    }

    /// Where a point of the knuckle built at `p` is.
    fn moved(&self, p: DVec3, (turn, ball): (DMat3, DVec3)) -> DVec3 {
        ball + turn * (p - self.lower[2])
    }

    /// The lower arm's angle with the wheel's middle `up`.
    fn angle(&self, up: f64, rack: f64) -> Option<f64> {
        let reach = (self.lower[2] - self.lower[0]).length();
        let mut angle = -up / reach;
        for _ in 0..30 {
            let high = |a: f64| Some(self.moved(self.wheel, self.knuckle(a, rack)?).y - self.wheel.y - up);
            let slope = (high(angle + 1e-6)? - high(angle - 1e-6)?) / 2e-6;
            angle -= high(angle)? / slope;
        }
        angle.is_finite().then_some(angle)
    }

    /// How the wheel stands with its middle `up`, m, and the rack slid out by `rack`, m. `None` where the links do not reach.
    #[must_use]
    pub fn at(&self, up: f64, rack: f64) -> Option<Stand> {
        let knuckle = self.knuckle(self.angle(up, rack)?, rack)?;
        Some(stand(self.moved(self.wheel, knuckle), knuckle.0 * DVec3::Z, (self.wheel, self.radius)))
    }

    /// How far the point of the wheel that touches the ground goes ahead and out for each metre it goes up, its brake locked: the slopes of the lines
    /// to the arms' instant centres. A brake's push back is held off the spring by the first (anti-dive), and a side push by the second (the roll
    /// centre, half the track times it over the ground).
    #[must_use]
    pub fn slopes(&self) -> Option<[f64; 2]> {
        let foot = self.wheel - DVec3::Y * self.radius;
        let [low, high] = [-1e-4, 1e-4].map(|a| self.knuckle(a, 0.0).map(|k| self.moved(foot, k)));
        let gone = high? - low?;
        Some([gone.x / gone.y, gone.z / gone.y])
    }
}
