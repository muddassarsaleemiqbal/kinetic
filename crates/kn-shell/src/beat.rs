//! One moment for the whole picture (`docs/design/look-stability.md`, MS-2).
//!
//! A lab's world goes on in beats of a sixtieth of a second, four solver steps, however fast pictures are drawn: the
//! systems that step it and that move what is drawn run in Bevy's `FixedUpdate`, never in `Update`. What is drawn is then
//! blended between the last two beats, everything by the same fraction and the camera too. So a truck moves evenly at
//! 60, at 120 and at an uneven number of pictures a second; stepped once a picture, as most labs once were, it went
//! twice as fast on a display that is twice as fast.

use core::time::Duration;
use std::time::Instant;

use bevy::prelude::*;
use kn_math::{DQuat, DVec3};

use crate::boot::Steady;
use crate::camera::Flyer;
use crate::stage::Placed;

/// A beat: four of the solver's steps at 240 Hz. The agent player's steady clock counts pictures of this very length.
pub const BEAT: Duration = Duration::from_nanos(16_666_667);

/// How much of a bar across a thing that turns `rate` rad/s is seen, 0 to 1, when the lab's clock goes at `speed` of
/// real time ([`Time<Virtual>`]'s relative speed). One that turns most of the way to the next place it looks the same
/// between two pictures seems to jump about, or to turn backwards, where an eye sees a blur: past a quarter of a radian
/// a sixtieth of a second it goes, and by half a radian it is gone. Slowed, it can be followed.
#[must_use]
pub fn seen(rate: f64, speed: f64) -> f32 {
    (2.0 - crate::draw::f32_of(rate.abs() * speed * BEAT.as_secs_f64()) / 0.25).clamp(0.0, 1.0)
}
/// How far something turns in a beat before its `whirl` is asked which way it went, rad: short of it the shorter way
/// between its two places is the way it took.
const PLAIN: f64 = 1.5;
/// The most beats one picture may wait for, a fifteenth of a second; past that the lab goes slower than real time
/// rather than falling ever further behind.
const MOST: u32 = 4;
/// The wall time a picture's beats may take before the next is given fewer: at 30 a second a picture has 33 ms, and
/// drawing takes the rest.
const BUDGET: Duration = Duration::from_millis(12);

/// Where a placed thing was a beat ago; `None` until it has seen one begin.
#[derive(Component, Clone, Copy, Debug, Default, PartialEq)]
pub struct Before(pub Option<Placed>);

/// How far a thing may go in one beat and still be blended, m: one that goes further was put elsewhere, like a mark on
/// a belt that comes round again.
#[derive(Component, Clone, Copy, Debug, PartialEq)]
pub struct Leap(pub f64);

impl Default for Leap {
    /// 20 m, 1,200 m/s.
    fn default() -> Self {
        Self(20.0)
    }
}

/// How far the picture is from the last beat but one to the last, 0 to 1.
#[derive(Resource, Clone, Copy, Debug, Default, PartialEq)]
pub struct Moment(f64);

impl Moment {
    /// Between a point of the last beat but one and the same of the last.
    #[must_use]
    pub fn between(self, before: DVec3, now: DVec3) -> DVec3 {
        before + (now - before) * self.0
    }

    /// Between two turns, the short way round.
    #[must_use]
    pub fn turned(self, before: DQuat, now: DQuat) -> DQuat {
        before.slerp(now, self.0)
    }

    /// Between a turn and the one a beat later of a thing that turned at `whirl` rad/s then: more than half a turn a
    /// beat, the shorter way between them is not the way it went, and slowed it would seem to turn backwards. So the turn
    /// about its own axis is the measured one and the whole turns that bring it nearest its rate, and what is left over
    /// (the axis itself moving) goes the short way.
    #[must_use]
    pub fn whirled(self, before: DQuat, now: DQuat, whirl: DVec3) -> DQuat {
        let Some(axis) = whirl.try_normalize().filter(|_| whirl.length() * BEAT.as_secs_f64() > PLAIN) else {
            return self.turned(before, now);
        };
        let went = now * before.inverse();
        let about = 2.0 * kn_math::det::atan2(DVec3::new(went.x, went.y, went.z).dot(axis), went.w);
        let whole = ((whirl.length() * BEAT.as_secs_f64() - about) / core::f64::consts::TAU).round();
        let about = about + whole * core::f64::consts::TAU;
        let rest = now * (DQuat::from_axis_angle(axis, about) * before).inverse();
        self.turned(DQuat::IDENTITY, rest) * DQuat::from_axis_angle(axis, about * self.0) * before
    }

    /// Where a thing is in the picture.
    #[must_use]
    pub fn of(self, before: Option<Placed>, now: Placed, leap: Leap) -> Placed {
        let Some(before) = before.filter(|b| *b != now && (now.position - b.position).length() < leap.0) else {
            return now;
        };
        let rotation = self.whirled(before.rotation, now.rotation, now.whirl.rate);
        let pivot = now.whirl.pivot;
        let position = if pivot == DVec3::ZERO {
            self.between(before.position, now.position)
        } else {
            let [was, is] = [before, now].map(|p| p.position + p.rotation * pivot);
            self.between(was, is) - rotation * pivot
        };
        Placed {
            position,
            rotation,
            whirl: now.whirl,
            scale: before.scale.lerp(now.scale, crate::draw::f32_of(self.0)),
        }
    }
}

/// When the beat under way began, and the wall time of the last eight.
#[derive(Resource, Default)]
pub(crate) struct Pace {
    began: Option<Instant>,
    took: [Duration; 8],
}

impl Pace {
    /// Another beat took `wall`.
    fn note(&mut self, wall: Duration) {
        self.took.rotate_right(1);
        if let Some(newest) = self.took.first_mut() {
            *newest = wall;
        }
    }

    /// How many beats fit in a picture, by the quickest of the last eight: a scene that is heavy has no quick one, and
    /// one beat the machine was busy in does not make the scene stumble.
    fn fits(&self) -> u32 {
        let quickest = self.took.iter().min().map_or(0, Duration::as_micros);
        let fits = BUDGET.as_micros().checked_div(quickest).unwrap_or(u128::from(MOST));
        u32::try_from(fits).unwrap_or(MOST).clamp(1, MOST)
    }
}

/// Before a beat's work: where everything is becomes where it was.
pub(crate) fn begin(mut pace: ResMut<Pace>, mut placed: Query<(&Placed, &mut Before)>, mut camera: Query<&mut Flyer>) {
    pace.began = Some(Instant::now());
    placed.par_iter_mut().for_each(|(now, mut before)| {
        before.set_if_neq(Before(Some(*now)));
    });
    for mut flyer in &mut camera {
        flyer.turn_over();
    }
}

/// After a beat's work: how long it took.
pub(crate) fn end(mut pace: ResMut<Pace>) {
    let wall = pace.began.take().map_or(Duration::ZERO, |b| b.elapsed());
    pace.note(wall);
}

/// Before the clock is read: how many beats the next picture may wait for, so that a scene whose beat takes long is
/// drawn after each instead of after several.
pub(crate) fn allow(pace: Res<Pace>, steady: Res<Steady>, mut time: ResMut<Time<Virtual>>) {
    time.set_max_delta(BEAT * if steady.0 { MOST } else { pace.fits() });
}

/// After the beats: where the picture stands between the last two.
pub(crate) fn stand(time: Res<Time<Fixed>>, mut moment: ResMut<Moment>) {
    moment.set_if_neq(Moment(time.overstep_fraction_f64()));
}

#[cfg(test)]
mod tests;
