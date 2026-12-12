//! The audited `unsafe` boundary for the macOS calls the frame needs (`docs/design/rendering.md` §3.5 and §6.1): today
//! a thread's quality-of-service class, which decides the cores macOS lets it run on. Only background QoS is kept to
//! the efficiency cores; utility, user-initiated and user-interactive threads may run on either kind, preferring the
//! performance cores (Apple, "Tuning your code's performance for Apple silicon"; `<sys/qos.h>`).
//!
//! The `unsafe` calls are `pthread_set_qos_class_self_np` and `qos_class_self` from `libSystem`, which take integers by
//! value or nothing and read or set only the calling thread's scheduling class. Off macOS every call is a no-op that reports it did nothing.

/// A thread's quality-of-service class, from most urgent to least.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Qos {
    /// Work the user is waiting on this frame: the main, render and simulation threads.
    UserInteractive,
    /// Work the user started and waits for soon: the engine's compute pool.
    UserInitiated,
    /// Long work the user does not wait on: the simulation's cold pool.
    Utility,
    /// Maintenance kept on the efficiency cores: streaming, file reads.
    Background,
}

impl Qos {
    /// Its `qos_class_t` value (`<sys/qos.h>`).
    const fn raw(self) -> u32 {
        match self {
            Self::UserInteractive => 0x21,
            Self::UserInitiated => 0x19,
            Self::Utility => 0x11,
            Self::Background => 0x09,
        }
    }
}

/// The calling thread's QoS class, if it has one of these (`None` for the default and unspecified classes, and off
/// macOS).
#[must_use]
pub fn current_thread() -> Option<Qos> {
    match imp::get() {
        0x21 => Some(Qos::UserInteractive),
        0x19 => Some(Qos::UserInitiated),
        0x11 => Some(Qos::Utility),
        0x09 => Some(Qos::Background),
        _ => None,
    }
}

/// Sets the calling thread's QoS class at its default relative priority. Returns whether macOS took it (always
/// `false` off macOS).
#[must_use]
pub fn set_current_thread(qos: Qos) -> bool {
    imp::set(qos.raw())
}

#[cfg(target_os = "macos")]
#[expect(unsafe_code, reason = "the audited QoS call: two integers by value, the calling thread's class alone")]
mod imp {
    // SAFETY: the declarations match `<pthread/qos.h>` and `<sys/qos.h>`: `int pthread_set_qos_class_self_np(qos_class_t,
    // int)` and `qos_class_t qos_class_self(void)`, with `qos_class_t` an `unsigned int` enumeration; `libSystem` is
    // linked into every macOS process.
    unsafe extern "C" {
        fn pthread_set_qos_class_self_np(qos_class: u32, relative_priority: i32) -> i32;
        fn qos_class_self() -> u32;
    }

    /// The calling thread's class.
    pub(super) fn get() -> u32 {
        // SAFETY: takes nothing and reads only the calling thread's scheduling class.
        unsafe { qos_class_self() }
    }

    /// Sets the calling thread's class `raw`; whether it returned success.
    pub(super) fn set(raw: u32) -> bool {
        // SAFETY: both arguments are plain integers (a valid class and relative priority 0, within its documented
        // range of −15 to 0), and the call reads and changes only the calling thread's scheduling state.
        unsafe { pthread_set_qos_class_self_np(raw, 0) == 0 }
    }
}

#[cfg(not(target_os = "macos"))]
mod imp {
    /// Does nothing off macOS.
    pub(super) fn set(_raw: u32) -> bool {
        false
    }

    /// No class off macOS.
    pub(super) fn get() -> u32 {
        0
    }
}

#[cfg(test)]
mod tests;
