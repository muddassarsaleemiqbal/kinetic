//! Pictures of the screen: one, or a film of every frame in a row, saved as PNG files on the task pool's threads.
//!
//! Each frame of a film is asked for in the frame it shows, so none is skipped or taken twice; the GPU's copies come
//! back a few frames later and are written while the game goes on. When the disk falls behind, the game waits for it
//! ([`WAITING`]) rather than keep a growing pile of pictures in memory; its clock does not see the wait, since a film
//! runs on the steady clock (`window`).

use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use bevy::prelude::*;
use bevy::render::view::screenshot::{Screenshot, ScreenshotCaptured};
use bevy::tasks::AsyncComputeTaskPool;

use super::screen::Screen;

/// Pictures being written at once before the game waits for the disk: about 60 MB of them at 1080p.
const WAITING: u32 = 8;

/// The film being taken, and the pictures not yet on disk.
#[derive(Resource, Default)]
pub(crate) struct Film {
    left: u32,
    next: u32,
    folder: PathBuf,
    turn: (f32, f32),
    /// Pictures asked for and not yet on disk.
    unsaved: Arc<AtomicU32>,
    /// Of those, the ones back from the GPU and being written.
    writing: Arc<AtomicU32>,
    /// Why the first picture that could not be saved was not.
    failure: Arc<Mutex<Option<String>>>,
}

impl Film {
    /// Starts a film of the next `frames` frames in `folder`, the mouse moved by `turn` in each.
    pub(super) fn start(&mut self, frames: u32, folder: &str, turn: (f32, f32)) -> Result<(), String> {
        std::fs::create_dir_all(folder).map_err(|e| format!("cannot make {folder}: {e}"))?;
        (self.left, self.next, self.folder, self.turn) = (frames, 0, folder.into(), turn);
        Ok(())
    }

    /// Whether a film is being taken, so the clock keeps an exact beat.
    pub(super) const fn rolling(&self) -> bool {
        self.left > 0
    }

    /// While a film is being taken: asks for this frame's picture and returns the mouse's motion in it.
    pub(super) fn roll(&mut self, commands: &mut Commands, screen: &Screen) -> Option<(f32, f32)> {
        if self.left == 0 {
            return None;
        }
        while self.writing.load(Ordering::Acquire) >= WAITING {
            std::thread::sleep(Duration::from_millis(1));
        }
        self.left -= 1;
        let path = self.folder.join(format!("{:04}.png", self.next));
        self.next += 1;
        self.shoot(commands, screen, path);
        Some(self.turn)
    }

    /// Asks for a picture of this frame, saved at `path`: from the offscreen picture, never the window's surface
    /// (`screen`).
    pub(super) fn shoot(&self, commands: &mut Commands, screen: &Screen, path: PathBuf) {
        let (unsaved, writing, failure) = (self.unsaved.clone(), self.writing.clone(), self.failure.clone());
        unsaved.fetch_add(1, Ordering::AcqRel);
        commands.spawn(Screenshot::image(screen.0.clone())).observe(move |shot: On<ScreenshotCaptured>| {
            let (image, path) = (shot.image.clone(), path.clone());
            let (unsaved, writing, failure) = (unsaved.clone(), writing.clone(), failure.clone());
            writing.fetch_add(1, Ordering::AcqRel);
            let write = move || {
                if let Err(e) = save(image, &path)
                    && let Ok(mut first) = failure.lock()
                {
                    first.get_or_insert(e);
                }
                writing.fetch_sub(1, Ordering::AcqRel);
                unsaved.fetch_sub(1, Ordering::AcqRel);
            };
            AsyncComputeTaskPool::get().spawn(async move { write() }).detach();
        });
    }

    /// Whether any picture asked for is not on disk yet.
    pub(super) fn saving(&self) -> bool {
        self.unsaved.load(Ordering::Acquire) > 0
    }

    /// Why a picture could not be saved, once.
    pub(super) fn failed(&self) -> Option<String> {
        self.failure.lock().ok()?.take()
    }
}

/// Writes `image` at `path`, without its alpha.
fn save(image: Image, path: &std::path::Path) -> Result<(), String> {
    let picture = image.try_into_dynamic().map_err(|e| format!("cannot read the screen: {e}"))?;
    picture.to_rgb8().save(path).map_err(|e| format!("cannot save {}: {e}", path.display()))
}
