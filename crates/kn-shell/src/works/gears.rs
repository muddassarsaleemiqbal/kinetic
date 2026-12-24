//! Gears that turn one another, as they are seen with their case off: a pair, a box of them on its layshaft with the sleeves that pick one, and an axle's differential.
//!
//! A gear's teeth pass faster than it turns, so they go into the disc they sweep long before its mark does.

use kn_geom::Shape;
use kn_math::{DQuat, DVec3, det};

use super::{IRON, MARK, STEEL, Spin, VEIL, Works, rod, within};
use crate::{Paint, Placed};

/// How far apart a gear's teeth stand along its rim and how tall they are, m.
const PITCH: f64 = 0.036;
const TALL: f64 = 0.014;
/// How many of its teeth go by in the time in which a mark on a shaft would have to go round for it to be as hard to follow.
const FOLLOWED: f64 = 8.0;
/// How many times slower than its input a box's head turns its layshaft where it isn't said.
const HEAD: f64 = 1.9;
/// A gear's width, a sleeve's, and how far that slides, as shares of the distance between the shafts.
const WIDE: f64 = 0.2;
const SLEEVE: f64 = 0.16;
const SLIDES: f64 = 0.11;
/// How much closer reverse's two gears are than to meet, and the idler between them, as shares of the same.
const APART: f64 = 0.8;
const IDLER: f64 = 0.28;
/// An axle's gears as shares of its ring's radius: the side gears, the spiders between them, and how far out these are.
const SIDE: f64 = 0.24;
const SPIDER: f64 = 0.2;

/// A gearbox with a layshaft, its forward gears always in mesh.
#[derive(Clone, Copy, Debug)]
pub struct GearTrain<'a> {
    /// Its input's turns for each of its main shaft's, gear by gear, while its input turns the layshaft by its first head: reverse under nought. 1 is straight through where it has one head.
    pub ratios: &'a [f64],
    /// How many times slower each of its head pairs, one or a splitter's two, turns the layshaft, and the one that does.
    pub heads: &'a [f64],
    /// Which of these is in.
    pub head: usize,
    /// The distance between its shafts, m.
    pub apart: f64,
    /// The gear whose sleeve is in.
    pub chosen: Option<usize>,
    /// How its input and its main shaft turn.
    pub turns: [Spin; 2],
}

/// Where the pieces of a box stand, by along, up and aside, m.
type On<'a> = &'a dyn Fn(f64, f64, f64) -> Placed;

impl Works {
    /// A gear about `at`'s x: its pitch radius and width, m, in `paint`.
    pub fn gear(&mut self, at: &Placed, [radius, wide]: [f64; 2], paint: Paint, spin: Spin) {
        self.shaft((wide, radius - 0.5 * TALL), paint, at, spin);
        let around = core::f64::consts::TAU * radius / PITCH;
        let n = (6_u32..60).find(|&n| f64::from(n) + 0.5 >= around).unwrap_or(60);
        let step = core::f64::consts::TAU / f64::from(n);
        let (there, _) = self.split(spin.rate * f64::from(n) / FOLLOWED);
        let whirl = at.rotation * DVec3::X * spin.rate;
        // Narrower than the disc, so that no two faces lie in one plane, and short enough that its tip stops just inside the
        // pitch circle, where the gear it meshes with brings its own tips.
        let tooth = Shape::cuboid(DVec3::new(0.92 * wide, 1.5 * TALL, 0.42 * step * radius));
        // The disc's mark stands between two teeth, never along one: a gear of some 0.2 m has its mark as high as their tips.
        for k in 0..n {
            let turned = at.rotation * DQuat::from_rotation_x(spin.angle + step * (f64::from(k) + 0.5));
            let out = at.position + turned * (DVec3::Y * (radius - 0.8 * TALL));
            let place = Placed::at(out).turned(turned).whirling_about(whirl, at.position);
            self.put(tooth, paint, place.scaled([1.0, there, there].into()));
        }
    }

    /// A gearbox from `frame` on along its x, its input and its main shaft on that line and its layshaft under it. How long it is, m.
    pub fn gearbox(&mut self, frame: &Placed, train: &GearTrain) -> f64 {
        let GearTrain { ratios, heads, head, apart, chosen, turns: [input, main] } = *train;
        let on = |x: f64, y: f64, z: f64| Placed::at(within(frame, DVec3::new(x, y, z))).turned(frame.rotation);
        let slower = heads.get(head).copied().unwrap_or(HEAD);
        let base = heads.first().copied().unwrap_or(HEAD);
        let lay = input.geared(-1.0 / slower);
        let start = 0.3 * apart;
        let mut x = start;
        // Its head pairs, a splitter's with their sleeve between.
        for (k, &slows) in heads.iter().enumerate() {
            x = self.mesh(&on, x, (1.0 / slows, apart), lay);
            if heads.len() > 1 && k == 0 {
                self.sleeve(&on, x, apart, Some(if head == 0 { -1.0 } else { 1.0 }), input);
                x += (SLEEVE + 2.0 * SLIDES) * apart;
            }
        }
        let split = x - 0.02 * apart;
        self.shaft((split, 0.13 * apart), STEEL, &on(0.5 * split, 0.0, 0.0), input);
        // Forward from the straight one down to first, then reverse, by twos with a sleeve between.
        let mut order: Vec<(usize, f64)> = ratios.iter().copied().enumerate().collect();
        let rank = |r: f64| if r < 0.0 { f64::INFINITY } else { r };
        order.sort_by(|a, b| rank(a.1).total_cmp(&rank(b.1)));
        let straight = |r: f64| heads.len() == 1 && (r - 1.0).abs() < 1e-9;
        for pair in order.chunks(2) {
            let mut from = x;
            for (k, &(_, ratio)) in pair.iter().enumerate() {
                if !straight(ratio) {
                    x = self.mesh(&on, x, (ratio / base, apart), lay);
                }
                if k == 0 {
                    from = x;
                    x += (SLEEVE + 2.0 * SLIDES) * apart;
                }
            }
            let place = pair.iter().position(|(gear, _)| chosen == Some(*gear));
            self.sleeve(&on, from, apart, place.map(|k| if k == 0 { -1.0 } else { 1.0 }), main);
        }
        let (from, end) = (split + 0.03 * apart, x + 0.15 * apart);
        self.shaft((end - from, 0.09 * apart), STEEL, &on(0.5 * (from + end), 0.0, 0.0), main);
        self.shaft((x - 0.5 * start, 0.12 * apart), IRON, &on(0.5 * (x + 0.5 * start), -apart, 0.0), lay);
        // The tray of its case.
        let tray = Shape::cuboid(DVec3::new(x - 0.4 * start, 0.02, 0.8 * apart));
        self.put(tray, VEIL, on(0.5 * (x + 0.4 * start), -1.8 * apart, 0.0));
        end
    }

    /// A sleeve in the gap from `x` on, `toward` one of its gears or between them, turning with its shaft.
    fn sleeve(&mut self, on: On, x: f64, apart: f64, toward: Option<f64>, spin: Spin) {
        let middle = x + (0.5 * SLEEVE + SLIDES + toward.unwrap_or(0.0) * SLIDES) * apart;
        self.shaft((SLEEVE * apart, 0.27 * apart), BRONZE, &on(middle, 0.0, 0.0), spin);
    }

    /// The layshaft's gear at `x` and the one it turns on the line over it, `ratio` times as slow as it; under nought, with an idler between. Where the next can stand.
    fn mesh(&mut self, on: On, x: f64, (ratio, apart): (f64, f64), lay: Spin) -> f64 {
        let (wide, back) = (WIDE * apart, ratio < 0.0);
        let x = x + 0.56 * wide;
        let whole = if back { APART * apart } else { apart };
        let small = whole / (1.0 + ratio.abs());
        self.gear(&on(x, 0.0, 0.0), [whole - small, wide], STEEL, lay.geared(-1.0 / ratio));
        self.gear(&on(x, -apart, 0.0), [small, 1.12 * wide], IRON, lay);
        if back {
            let idler = IDLER * apart;
            let [far, near] = [whole - small + idler, small + idler];
            let down = 0.5 * (far * far - near * near + apart * apart) / apart;
            let aside = det::sqrt((far * far - down * down).max(0.0));
            self.gear(&on(x, -down, aside), [idler, 1.05 * wide], IRON, lay.geared(-small / idler));
        }
        x + 0.56 * wide + 0.05 * apart
    }

    /// A planetary set about `at`'s x, its ring's radius and its width, m: how its sun and its planets' carrier turn, and the sun's turns for each of the carrier's while the ring stands.
    pub fn planetary(&mut self, at: &Placed, [ring, wide]: [f64; 2], [sun, carrier]: [Spin; 2], low: f64) {
        let small = ring / (low - 1.0);
        let planet = 0.5 * (ring - small);
        self.gear(at, [small, 1.1 * wide], STEEL, sun);
        let turned = at.rotation * DQuat::from_rotation_x(carrier.angle);
        let whirl = at.rotation * DVec3::X * carrier.rate;
        let on = |k: u32, of: u32, out: f64, frame: DQuat, whirl: DVec3| {
            let turn = frame * DQuat::from_rotation_x(core::f64::consts::TAU * f64::from(k) / f64::from(of));
            Placed::at(at.position + turn * (DVec3::Y * out)).turned(turn).whirling_about(whirl, at.position)
        };
        let rolls = Spin { angle: carrier.angle - sun.angle, rate: carrier.rate - sun.rate }.geared(small / planet);
        for k in 0..3 {
            self.gear(&on(k, 3, small + planet, turned, whirl), [planet, wide], BRONZE, rolls);
        }
        self.shaft(
            (0.12 * wide, 0.8 * ring),
            IRON,
            &Placed::at(within(at, DVec3::X * (-0.75 * wide))).turned(at.rotation),
            carrier,
        );
        // The ring: sixteen pieces round it, one of them marked.
        let ratio = low - 1.0;
        let of = |sun: f64, carrier: f64| (carrier * low - sun) / ratio;
        let ringed = at.rotation * DQuat::from_rotation_x(of(sun.angle, carrier.angle));
        let whirl = at.rotation * DVec3::X * of(sun.rate, carrier.rate);
        let pieces = 16_u32;
        let long = core::f64::consts::TAU * (ring + 0.04) / f64::from(pieces) + 0.004;
        for k in 0..pieces {
            // Every second one a little narrower, so that no two that overlap lie in one plane.
            let wide = if k % 2 == 0 { 1.2 * wide } else { 1.12 * wide };
            let paint = if k == 0 { MARK } else { IRON };
            self.put(Shape::cuboid(DVec3::new(wide, 0.03, long)), paint, on(k, pieces, ring + 0.022, ringed, whirl));
        }
    }

    /// An axle's differential, its half-shafts along `at`'s x and its pinion's shaft `long` along `−z`: how its cage and its two sides turn, its ring's radius, m, and how many
    /// times as fast its pinion goes.
    pub fn differential(&mut self, at: &Placed, cage: Spin, sides: [Spin; 2], ([ring, long], ratio): ([f64; 2], f64)) {
        let on = |p: DVec3| Placed::at(within(at, p)).turned(at.rotation);
        let whirl = at.rotation * DVec3::X * cage.rate;
        let (there, _) = self.split(cage.rate);
        let left = -0.42 * ring;
        self.gear(&on(DVec3::X * left), [ring, 0.16 * ring], STEEL, cage);
        // The pinion bears on the ring's face, before its cage.
        let small = ring / ratio;
        let turn = DQuat::from_rotation_y(core::f64::consts::FRAC_PI_2);
        let pinion = on(DVec3::new(left + 0.08 * ring + small, 0.0, -0.86 * ring));
        let pinion = pinion.turned(at.rotation * turn);
        self.gear(&pinion, [small, 0.22 * ring], IRON, cage.geared(ratio));
        let shaft = on(DVec3::new(left + 0.08 * ring + small, 0.0, -0.97 * ring - 0.5 * long));
        self.shaft((long, 0.45 * small), STEEL, &shaft.turned(at.rotation * turn), cage.geared(ratio));
        // Its cage: two arms from the ring to a cap, going round with it, and the spiders' pin across between them.
        let turned = at.rotation * DQuat::from_rotation_x(cage.angle);
        let mut put = |shape: Shape, paint: Paint, p: DVec3, turn: DQuat| {
            let place = Placed::at(at.position + turned * p).turned(turned * turn);
            self.put(shape, paint, place.whirling_about(whirl, at.position).scaled([1.0, there, there].into()));
        };
        for side in [-1.0, 1.0] {
            let arm = Shape::cuboid(DVec3::new(0.86 * ring, 0.07 * ring, 0.24 * ring));
            put(arm, MARK, DVec3::new(0.05 * ring, side * 0.55 * ring, 0.0), DQuat::IDENTITY);
        }
        let stands = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
        put(rod(1.08 * ring, 0.05 * ring), STEEL, DVec3::ZERO, stands);
        self.shaft((0.07 * ring, 0.62 * ring), IRON, &on(DVec3::X * (0.5 * ring)), cage);
        // The spiders turn on it as the sides go apart, each a half of that against the cage.
        let [a, b] = sides;
        let rolls = Spin { angle: 0.5 * (a.angle - b.angle), rate: 0.5 * (a.rate - b.rate) }.geared(SIDE / SPIDER);
        for side in [-1.0, 1.0] {
            let place = Placed::at(at.position + turned * (DVec3::Y * (side * 0.8 * SIDE * ring)));
            let place = place.turned(turned * stands);
            self.gear(&place, [SPIDER * ring, 0.1 * ring], STEEL, rolls.geared(side));
        }
        for (spin, side) in sides.into_iter().zip([-1.0, 1.0]) {
            self.gear(&on(DVec3::X * (side * 0.8 * SPIDER * ring)), [SIDE * ring, 0.1 * ring], IRON, spin);
        }
    }
}

/// A sleeve's and a planet's paint.
const BRONZE: Paint = Paint { rgb: [196, 164, 84], metal: true };

#[cfg(test)]
mod tests {
    use super::*;

    const BOX: [f64; 6] = [6.7, 3.8, 2.3, 1.48, 1.0, -6.3];

    fn drawn(angle: f64, chosen: Option<usize>) -> Vec<crate::works::Bit> {
        let mut works = Works::new(1.0);
        let ratio = chosen.and_then(|k| BOX.get(k)).copied().unwrap_or(1.0);
        let turns = [Spin { angle, rate: 0.1 }, Spin { angle: angle / ratio, rate: 0.1 / ratio }];
        let train = GearTrain { ratios: &BOX, heads: &[HEAD], head: 0, apart: 0.2, chosen, turns };
        let long = works.gearbox(&Placed::at(DVec3::ZERO), &train);
        assert!((0.6..1.4).contains(&long), "{long}");
        works.bits
    }

    /// Whatever gear is in, a box's pieces are the same ones; only its sleeves stand elsewhere.
    #[test]
    fn a_box_keeps_its_gears_in_every_gear() {
        let open = drawn(1.0, None);
        for k in 0..BOX.len() {
            let bits = drawn(1.0, Some(k));
            assert_eq!(bits.len(), open.len());
            assert!(bits.iter().zip(&open).all(|(a, b)| a.shape == b.shape && a.paint == b.paint));
            let moved = bits.iter().zip(&open).filter(|(a, b)| (a.at.position.x - b.at.position.x).abs() > 0.01);
            // A sleeve and its mark.
            assert_eq!(moved.count(), 2, "gear {k}");
        }
    }

    /// Two gears in mesh pass each other at the same speed where they meet.
    #[test]
    fn what_meshes_goes_along() {
        let mut works = Works::new(1.0);
        let on = |x: f64, y: f64, z: f64| Placed::at(DVec3::new(x, y, z));
        for ratio in BOX {
            works.bits.clear();
            let _ = works.mesh(&on, 0.0, (ratio / HEAD, 0.2), Spin { angle: 0.0, rate: 1.0 });
            let discs: Vec<_> = works.bits.iter().filter(|b| matches!(b.shape, Shape::Cylinder { .. })).collect();
            let rim = |b: &crate::works::Bit| {
                let radius = b.shape.local_half_extents().y + 0.5 * TALL;
                (b.at.position, radius, b.at.whirl.rate.x * radius)
            };
            let [main, lay, rest @ ..] = discs.as_slice() else { panic!("a pair") };
            let (main, lay) = (rim(main), rim(lay));
            let meets = |a: (DVec3, f64, f64), b: (DVec3, f64, f64)| {
                assert!(((a.0 - b.0).length() - a.1 - b.1).abs() < 1e-9, "{ratio}");
                assert!((a.2 + b.2).abs() < 1e-9, "{ratio}: {} {}", a.2, b.2);
            };
            if let [idler] = rest {
                meets(main, rim(idler));
                meets(lay, rim(idler));
            } else {
                meets(main, lay);
            }
        }
    }
}
