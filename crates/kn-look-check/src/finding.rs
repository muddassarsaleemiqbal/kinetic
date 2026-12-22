//! What the checks write.

use std::fs::File;
use std::io::Write;

use bevy::prelude::*;
use serde::{Deserialize, Serialize};

/// A line of the file.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case", tag = "is")]
pub enum Finding {
    /// Something that must not be.
    Fault {
        /// The check, as `look-stability.md` numbers it.
        check: String,
        /// The picture it was found in.
        frame: u32,
        /// What it is.
        what: String,
    },
    /// Something left unchecked, and why.
    Unsearched {
        /// The picture.
        frame: u32,
        /// What was left.
        what: String,
    },
    /// What a picture was drawn from.
    Count {
        /// The picture.
        frame: u32,
        /// Drawn meshes.
        drawn: usize,
        /// Meshes in the store.
        meshes: usize,
        /// Paints in the store.
        paints: usize,
    },
}

/// The most faults of one check that are written: one cause can have thousands.
const MOST: usize = 20;

/// Where the findings go, and the count of pictures.
#[derive(Resource)]
pub(crate) struct Book {
    file: File,
    pub(crate) frame: u32,
    written: Vec<(String, usize)>,
}

impl Book {
    pub(crate) const fn new(file: File) -> Self {
        Self { file, frame: 0, written: Vec::new() }
    }

    pub(crate) fn fault(&mut self, check: &str, what: String) {
        let known = self.written.iter_mut().find(|(c, _)| c == check).map(|(_, n)| {
            *n += 1;
            *n
        });
        if known.is_none() {
            self.written.push((check.to_owned(), 1));
        }
        if known.is_none_or(|n| n <= MOST) {
            self.write(&Finding::Fault { check: check.to_owned(), frame: self.frame, what });
        }
    }

    pub(crate) fn unsearched(&mut self, what: String) {
        self.write(&Finding::Unsearched { frame: self.frame, what });
    }

    pub(crate) fn write(&mut self, finding: &Finding) {
        // A line that cannot be written is missed by the reader, who counts the pictures.
        if let Ok(line) = serde_json::to_string(finding) {
            let _ = writeln!(self.file, "{line}");
        }
    }
}
