//! The digger's arm as its pins lie, in the plane the house carries it in: `x` forward from the boom's foot pin, `y` up,
//! angles from `x` toward `y`. Every length is an estimate of the 20 t class, from the makers' data sheets of its
//! boom, stick and rams (5.7 m, 2.9 m; rams 120, 135 and 115 mm across, strokes 1.29, 1.49 and 1.12 m).

use core::f64::consts::PI;

/// A point in the arm's plane, m.
pub type Point = [f64; 2];

/// The boom from its foot pin to the stick's pin, and the stick from there to the bucket's, m.
pub const BOOM: f64 = 5.7;
pub const STICK: f64 = 2.9;
/// The boom rams' pins: on the house, from the boom's foot, and on the boom, along it and square to it.
pub const BOOM_RAM: [Point; 2] = [[0.6, -0.5], [2.631, 0.607]];
/// The stick ram's: on the boom, and on the stick's rear lever (along the stick from its pin, and outward).
pub const STICK_RAM: [Point; 2] = [[2.9, 0.85], [-0.74, 0.10]];
/// The bucket ram's foot on the stick; the rocker's pin on the stick and its length; the link from the rocker's end to
/// the bucket's ear, and the ear's distance from the bucket's pin, a quarter turn from the teeth.
pub const BUCKET_RAM: Point = [0.45, 0.55];
pub const ROCKER: Point = [2.48, 0.05];
pub const ROCKER_LENGTH: f64 = 0.62;
pub const LINK_LENGTH: f64 = 0.60;
pub const EAR: f64 = 0.46;
/// The teeth from the bucket's pin with its floor level.
pub const TEETH: Point = [-0.85, -1.15];

/// How far each joint goes: the boom over the level, the stick from the boom's line, the teeth from the stick's.
pub const BOOM_RANGE: [f64; 2] = [-45.0 * PI / 180.0, 60.0 * PI / 180.0];
pub const STICK_RANGE: [f64; 2] = [-150.0 * PI / 180.0, -30.0 * PI / 180.0];
pub const BUCKET_RANGE: [f64; 2] = [-120.0 * PI / 180.0, 45.0 * PI / 180.0];

/// `p` turned by `angle`.
#[must_use]
pub fn turned([x, y]: Point, angle: f64) -> Point {
    let (s, c) = (libm::sin(angle), libm::cos(angle));
    [c * x - s * y, s * x + c * y]
}

/// `a + b`.
#[must_use]
pub fn plus(a: Point, b: Point) -> Point {
    [a[0] + b[0], a[1] + b[1]]
}

/// The distance from `a` to `b`, m.
#[must_use]
pub fn apart(a: Point, b: Point) -> f64 {
    libm::hypot(a[0] - b[0], a[1] - b[1])
}

/// The boom rams' length with the boom at `angle`.
#[must_use]
pub fn boom_ram(angle: f64) -> f64 {
    let [foot, head] = BOOM_RAM;
    apart(foot, turned(head, angle))
}

/// The stick ram's length with the stick at `angle` from the boom's line.
#[must_use]
pub fn stick_ram(angle: f64) -> f64 {
    let [foot, head] = STICK_RAM;
    apart(foot, plus([BOOM, 0.0], turned(head, angle)))
}

/// The bucket's ear and the rocker's end in the stick's frame, the teeth `angle` from the stick's line: the rocker's end
/// is where the circles of the rocker and the link meet, on the outer side.
#[must_use]
pub fn rocker(angle: f64) -> (Point, Point) {
    let ear = plus([STICK, 0.0], turned([EAR, 0.0], angle + 0.5 * PI));
    let d = apart(ROCKER, ear).max(1e-9);
    let along = (ROCKER_LENGTH * ROCKER_LENGTH - LINK_LENGTH * LINK_LENGTH + d * d) / (2.0 * d);
    let off = libm::sqrt((ROCKER_LENGTH * ROCKER_LENGTH - along * along).max(0.0));
    let u = [(ear[0] - ROCKER[0]) / d, (ear[1] - ROCKER[1]) / d];
    (ear, [ROCKER[0] + u[0] * along - u[1] * off, ROCKER[1] + u[1] * along + u[0] * off])
}

/// The bucket ram's length with the teeth at `angle` from the stick's line.
#[must_use]
pub fn bucket_ram(angle: f64) -> f64 {
    apart(BUCKET_RAM, rocker(angle).1)
}

/// How much a ram of `length` grows for each radian its joint turns, at `angle`, m: its lever.
#[must_use]
pub fn lever(length: fn(f64) -> f64, angle: f64) -> f64 {
    (length(angle + 1e-5) - length(angle - 1e-5)) / 2e-5
}

/// The direction of the teeth from the bucket's pin with its floor level.
#[must_use]
pub fn level() -> f64 {
    libm::atan2(TEETH[1], TEETH[0])
}

/// The boom's and the stick's joint angles that put the bucket's pin at `pin`, the elbow up, each inside its range; a
/// pin out of reach is taken as far out along its line as the arm goes.
#[must_use]
pub fn reach(pin: Point) -> [f64; 2] {
    let d = libm::hypot(pin[0], pin[1]);
    let inner = |a: f64, b: f64, far: f64| libm::acos(((a * a + b * b - far * far) / (2.0 * a * b)).clamp(-1.0, 1.0));
    let stick = (inner(BOOM, STICK, d) - PI).clamp(STICK_RANGE[0], STICK_RANGE[1]);
    // Its true distance at the stick's angle taken, so a clamped stick still points at the pin.
    let d = libm::hypot(BOOM + STICK * libm::cos(stick), STICK * libm::sin(stick));
    let boom = libm::atan2(pin[1], pin[0]) + inner(BOOM, d, STICK);
    [boom.clamp(BOOM_RANGE[0], BOOM_RANGE[1]), stick]
}

/// The bucket's pin with the boom and the stick at these joint angles.
#[must_use]
pub fn pin([boom, stick]: [f64; 2]) -> Point {
    plus(turned([BOOM, 0.0], boom), turned([STICK, 0.0], boom + stick))
}
