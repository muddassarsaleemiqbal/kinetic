//! A chain on its sprocket's teeth (`tracks.md` §3.1): what they pull it with before it skips over them, by how tight its
//! slack run is and how far it is worn (`kn_track::running::Sprocket::passes`).

use kn_track::running::Sprocket;
use kn_units::Newtons;

use super::Guides;

impl Guides {
    /// The same guides with the chain driven by `sprocket`'s teeth, which it skips over when it is pulled too hard for its
    /// slack run's tension.
    #[must_use]
    pub const fn on_teeth(mut self, sprocket: Sprocket) -> Self {
        self.teeth = Some(sprocket);
        self
    }

    /// The most they pull it with as it is now, for [`crate::Track::set_teeth`]: wrapped on half of them.
    #[must_use]
    pub fn teeth(&self) -> Option<Newtons> {
        let sprocket = self.teeth?;
        let half = 0.5 * sprocket.round();
        let wrapped = (1_u32..=64).take_while(|&n| f64::from(n) <= half).last().unwrap_or(0);
        Some(self.settled.tension * sprocket.passes(self.stretch(), wrapped))
    }
}
