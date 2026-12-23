//! Stones that ride in a bucket (`terrain.md` §3.9).
//!
//! A stone no longer than a third of the bucket's lip goes in with the soil: excavators are chosen so that their bucket is some three times
//! as wide as the largest stone to be dug (an estimate from practice), and past that one jams across it or is shoved ahead. The lip must run under its middle
//! as it goes forward with its face up, and the bucket must have room. From then on it is part of the load ([`crate::Load`]): its
//! weight is the bucket's to carry and its bulk room that soil does not have, with no body to jostle the others.
//!
//! It lies on the soil that was in the bucket before it, so it goes over the lip when that soil is poured down to there; alone in it, when
//! the floor tips past rock's friction on steel. Then it is a body again, at the lip and at the lip's speed.

use kn_math::DVec3;
use kn_physics::{BodyDesc, Pose, Shape, World};

use super::dug::{Boulders, Dug, rock};
use super::paving::Slab;
use crate::load::Aboard;
use crate::{Bucket, Rest};

/// The longest stone that goes in, over the lip's width.
const PASSES: f64 = 1.0 / 3.0;
/// How near the lip a stone touches the bucket, m.
const NEAR: f64 = 0.02;

impl Boulders {
    /// After the world's step and the bucket's own: the stones dug up that `bucket` has run under are in it, and one that went over its
    /// lip is a body at it.
    pub fn ride(&mut self, world: &mut World, bucket: &mut Bucket) {
        if let Some((way, lip)) = bucket.gathering(world) {
            let mut i = 0;
            while let Some(stone) = self.dug.get(i) {
                if self.runs_under(world, stone, bucket, (way, lip)) && self.board(world, i, bucket) {
                    continue;
                }
                i += 1;
            }
        }
        self.over_the_lip(world, bucket);
    }

    /// Whether `bucket`, its lip from `lip[0]` to `lip[1]` going `way`, has run up to `stone` under its middle, and has room for it.
    fn runs_under(&self, world: &World, stone: &Dug, bucket: &Bucket, (way, lip): (DVec3, [DVec3; 2])) -> bool {
        let Some(pose) = world.pose(stone.body) else { return false };
        let wide = (lip[1] - lip[0]).length();
        if 2.0 * stone.half.max_element() > PASSES * wide {
            return false;
        }
        let reach = |axis: DVec3| {
            let sides = [DVec3::X * stone.half.x, DVec3::Y * stone.half.y, DVec3::Z * stone.half.z];
            sides.iter().map(|&s| (pose.rotation * s).dot(axis).abs()).sum::<f64>()
        };
        let off = pose.position - 0.5 * (lip[0] + lip[1]);
        let across = (lip[1] - lip[0]).normalize_or(DVec3::Z);
        let [long, deep] = bucket.load().floor();
        (-long.min(deep)..=reach(way) + NEAR).contains(&off.dot(way))
            && off.dot(across).abs() <= 0.5 * wide
            && (0.0..=reach(DVec3::Y) + 0.5 * long.min(deep)).contains(&off.y)
            && bucket.takes(stone.size() * stone.size() * stone.size())
    }

    /// The stone at `i` out of the world and into `bucket`. False, and it stays, where the bucket's body takes no payload.
    fn board(&mut self, world: &mut World, i: usize, bucket: &mut Bucket) -> bool {
        let Some(stone) = self.dug.get(i) else { return false };
        let Some((v, _)) = world.velocity(stone.body) else { return false };
        let kept = Aboard { half: stone.half, floor: stone.floor, struck: stone.struck, slab: stone.slab, over: 0.0 };
        if !bucket.take_stone(world, kept, v) {
            return false;
        }
        world.remove_body(stone.body);
        self.dug.remove(i);
        true
    }

    /// The next of the stones that went over `bucket`'s lip, once the last is clear of it.
    fn over_the_lip(&mut self, world: &mut World, bucket: &mut Bucket) {
        let Some((next, place, speed)) = bucket.next_over(world) else { return };
        let far = |d: &Dug| {
            world.pose(d.body).is_none_or(|p| (p.position - place).length() > d.half.length() + next.half.length())
        };
        if !self.dug.iter().all(far) {
            return;
        }
        let shape = Shape::cuboid(next.half * 2.0);
        let made = if next.slab.is_some() { Slab::material() } else { rock() };
        let desc = BodyDesc { velocity: speed, ..BodyDesc::dynamic(shape, made, Pose::at(place)) };
        let Ok(body) = world.add_body(&desc) else { return };
        if let Some(rest) = Rest::new(body, shape, made.friction) {
            let Aboard { half, floor, struck, slab, .. } = next;
            self.dug.push(Dug { body, rest: rest.through_loose(), half, floor, struck, slab });
            bucket.went_over();
        }
    }
}
