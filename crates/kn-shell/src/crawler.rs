//! A crawler's tracks, which the solver has as rows on the ground and no bodies: their shoes going round, the wheels
//! they run on and the frame between them, placed by the hull's pose and how far each sprocket has turned. Nothing here
//! is kept from one beat to the next: a shoe is always the same one, wherever round the loop it has got to.

use core::f64::consts::{FRAC_PI_2, PI};

use kn_body::Pose;
use kn_geom::Shape;
use kn_math::{DQuat, DVec3};
use kn_units::Meters;

use crate::{Paint, Placed};

/// A shoe's thickness, a road wheel's and a carrier roller's radius, m.
const THICK: f64 = 0.04;
const WHEEL: f64 = 0.14;
const CARRIER: f64 = 0.07;
/// A shoe's share of its pitch: the gap between it and the next shows the track running.
const SHOE: f64 = 0.86;
const CHAIN: Paint = Paint { rgb: [58, 56, 54], metal: false };
const STEEL: Paint = Paint { rgb: [92, 88, 86], metal: false };
const FRAME: Paint = Paint { rgb: [74, 72, 70], metal: false };

/// Two tracks under a hull, by their measures in its frame, `x` ahead: the sprockets at the rear.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Crawler {
    /// The length on the ground, from the sprocket's axle to the idler's, m.
    pub run: f64,
    /// The sprocket's pitch radius, and so its axle's height over the shoes' underside, m.
    pub radius: f64,
    /// The tracks' middles either side of the hull's, m.
    pub gauge: f64,
    /// The shoes' width and their pitch along the track, m.
    pub shoe: [f64; 2],
    /// The shoes' underside, from the hull's middle, m.
    pub bottom: f64,
    /// Road wheels a track.
    pub wheels: u32,
}

/// A part: where it is, its shape and its paint.
pub type Part = (Placed, Shape, Paint);

impl Crawler {
    /// The parts of both tracks under the hull at `hull`, the left (−z) one's sprocket and the right one's turned by
    /// `turned`, rad about the hull's `z`; always as many, in the same order.
    #[must_use]
    pub fn parts(&self, hull: &Pose, turned: [f64; 2]) -> Vec<Part> {
        let mut out = Vec::new();
        let [wide, _] = self.shoe;
        for (z, turned) in [-self.gauge, self.gauge].into_iter().zip(turned) {
            let mut put = |[x, y]: [f64; 2], about: f64, (shape, paint): (Shape, Paint)| {
                let at = hull.transform_point(DVec3::new(x, self.bottom + y, z));
                let turn = if matches!(shape, Shape::Cylinder { .. }) {
                    DQuat::from_rotation_y(FRAC_PI_2)
                } else {
                    DQuat::IDENTITY
                };
                out.push((Placed::at(at).turned(hull.rotation * DQuat::from_rotation_z(about) * turn), shape, paint));
            };
            let drum = |radius: f64, share: f64| Shape::Cylinder {
                half_length: Meters::new(0.5 * share * wide),
                radius: Meters::new(radius),
            };
            let (rear, inner) = (-0.5 * self.run, self.radius - THICK);
            for (at, about) in self.shoes(turned) {
                put(at, about, (Shape::cuboid(DVec3::new(SHOE * self.pitch(), THICK, wide)), CHAIN));
            }
            // Every wheel the track runs on, round or over turns with it, the small ones faster.
            let rolled = |radius: f64| turned * self.radius / radius;
            for k in 0..self.wheels {
                let x = rear + (f64::from(k) + 0.5) * self.run / f64::from(self.wheels.max(1));
                put([x, THICK + WHEEL], rolled(WHEEL), (drum(WHEEL, 0.5), STEEL));
            }
            for x in [-0.17, 0.17] {
                put([x * self.run, 2.0 * self.radius - THICK - CARRIER], rolled(CARRIER), (drum(CARRIER, 0.4), STEEL));
            }
            put([-rear, self.radius], turned, (drum(inner, 0.44), STEEL));
            // The sprocket's hub, and three bars across it, whose ends are its teeth.
            put([rear, self.radius], turned, (drum(0.8 * inner, 0.42), STEEL));
            for k in 0..3 {
                let bar = Shape::cuboid(DVec3::new(2.0 * inner, 0.12 * inner, 0.46 * wide));
                put([rear, self.radius], turned + f64::from(k) * PI / 3.0, (bar, FRAME));
            }
            let high = 0.7 * self.radius;
            put([0.0, self.radius], 0.0, (Shape::cuboid(DVec3::new(0.86 * self.run, high, 0.3 * wide)), FRAME));
        }
        out
    }

    /// The radius the shoes' middles go round the sprocket and the idler at, and the loop's length, m.
    fn round(&self) -> (f64, f64) {
        let r = self.radius - 0.5 * THICK;
        (r, 2.0 * self.run + 2.0 * PI * r)
    }

    /// How many shoes a track has: as many as fit at about their pitch.
    fn count(&self) -> u32 {
        let n = self.round().1 / self.shoe[1].max(0.02);
        (1..=1000u32).find(|&k| f64::from(k) + 0.5 > n).unwrap_or(1000)
    }

    /// The shoes' pitch as drawn, a whole number of them round the loop, m.
    fn pitch(&self) -> f64 {
        self.round().1 / f64::from(self.count())
    }

    /// Each shoe's middle, from the shoes' underside under the hull's middle, and how it is turned, the sprocket turned by
    /// `turned`: along the ground, up round the idler, back over the top and down round the sprocket.
    fn shoes(&self, turned: f64) -> Vec<([f64; 2], f64)> {
        let (r, whole) = self.round();
        let (half, bend) = (0.5 * self.run, PI * r);
        let on = |x: f64, a: f64| ([x + r * libm::sin(a), self.radius - r * libm::cos(a)], a);
        (0..self.count())
            .map(|k| {
                let s = (f64::from(k) * self.pitch() + turned * self.radius).rem_euclid(whole);
                if s < self.run {
                    on(s - half, 0.0)
                } else if s < self.run + bend {
                    on(half, (s - self.run) / r)
                } else if s < 2.0 * self.run + bend {
                    on(half - (s - self.run - bend), PI)
                } else {
                    on(-half, PI + (s - 2.0 * self.run - bend) / r)
                }
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TWENTY: Crawler =
        Crawler { run: 3.65, radius: 0.35, gauge: 1.2, shoe: [0.6, 0.19], bottom: -0.65, wheels: 9 };

    /// A machine that rolls on without slipping lays its shoes on the ground and leaves them there: those of its lower run
    /// stand still, on the ground, while it drives over them; and the next picture has the same parts, none gone further
    /// round than the track ran.
    #[test]
    fn a_shoe_on_the_ground_stands_still() {
        let at = |x: f64| {
            let hull = Pose::at(DVec3::new(x, -TWENTY.bottom, 0.0));
            TWENTY.parts(&hull, [-x / TWENTY.radius; 2])
        };
        let mut moved = 0.0;
        let mut last = at(0.0);
        for _ in 0..600 {
            moved += 0.8 / 60.0;
            let now = at(moved);
            assert_eq!(now.len(), last.len());
            let mut down = 0;
            for ((a, shape, _), (b, was, _)) in now.iter().zip(&last) {
                assert_eq!(shape, was);
                let gone = (a.position - b.position).length();
                assert!(gone < 2.1 * 0.8 / 60.0, "{gone} m in a beat");
                let low = |p: &Placed| p.position.y < 0.5 * THICK + 1e-9;
                if low(a) && low(b) {
                    assert!(gone < 1e-9, "a shoe slid {gone} m");
                    assert!((a.position.y - 0.5 * THICK).abs() < 1e-9);
                    down += 1;
                }
            }
            assert!(down >= 2 * 17, "{down} shoes on the ground");
            last = now;
        }
    }
}
