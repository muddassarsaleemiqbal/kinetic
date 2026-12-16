//! What can go wrong writing or reading a save.

use core::fmt;

/// A save that could not be written or read.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Error {
    /// The bytes ended before the value did.
    Ended,
    /// The bytes do not open with [`crate::MAGIC`].
    NotASave,
    /// A save of another version of the form.
    Version(u32),
    /// Bytes left over after the value.
    Trailing(usize),
    /// A value the form cannot hold or a type cannot take (a sequence of unknown length, a bad tag, text that is not
    /// UTF-8), or the type's own message.
    Message(String),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Ended => write!(f, "the save ended early"),
            Self::NotASave => write!(f, "not a save"),
            Self::Version(v) => write!(f, "a save of version {v}, not {}", crate::VERSION),
            Self::Trailing(n) => write!(f, "{n} bytes left over after the save"),
            Self::Message(m) => write!(f, "{m}"),
        }
    }
}

impl std::error::Error for Error {}

impl serde::ser::Error for Error {
    fn custom<T: fmt::Display>(msg: T) -> Self {
        Self::Message(msg.to_string())
    }
}

impl serde::de::Error for Error {
    fn custom<T: fmt::Display>(msg: T) -> Self {
        Self::Message(msg.to_string())
    }
}
