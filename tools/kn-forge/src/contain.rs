//! Contained faults (plan 1.42; `PLAN.md` §22.4): each run goes on a thread of its own, so a scene that panics while
//! it is built or run is reported as that run's fault and the forge goes on to the next, and one broken scene never
//! takes a whole report down.
//!
//! A thread of its own matters for timing too: a tiny world's step leaves the thread that stepped it as the one
//! thread of a pool of its own (`kn_physics::world::pool`), so a second scene run after it on the same thread would
//! run alone, and a hash meant for the whole pool would be taken on one thread. Each run starts on a fresh thread
//! outside every pool, as the first scene of a bench does.

use std::any::Any;

/// The stack each run gets, bytes: as a program's main thread has on the owner's Mac.
const STACK: usize = 8 << 20;

/// Runs `f` on a fresh thread, returning what it returns, or the panic's message if it panicked.
///
/// # Errors
///
/// The panic's message, when `f` panicked, or why its thread could not be started.
pub fn contained<T: Send>(f: impl FnOnce() -> T + Send) -> Result<T, String> {
    // The scene is dropped with its thread's unwind, and nothing it touched is used again.
    let before = kn_crash::last_written();
    std::thread::scope(|scope| {
        let thread = std::thread::Builder::new().name("kn-forge run".to_owned()).stack_size(STACK);
        match thread.spawn_scoped(scope, f) {
            Ok(handle) => handle.join().map_err(|payload| {
                let report = kn_crash::last_written().filter(|p| Some(p) != before.as_ref());
                let what = message(payload.as_ref());
                report.map_or_else(|| what.clone(), |p| format!("{what} (crash report {})", p.display()))
            }),
            Err(e) => Err(format!("could not start a thread for the run: {e}")),
        }
    })
}

/// A panic's message, from its payload.
fn message(payload: &(dyn Any + Send)) -> String {
    let text = payload
        .downcast_ref::<&str>()
        .map(|s| (*s).to_owned())
        .or_else(|| payload.downcast_ref::<String>().cloned())
        .unwrap_or_else(|| "a panic with no message".to_owned());
    format!("panicked: {text}")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_panic_is_caught_with_its_message_and_a_value_passes_through() {
        assert_eq!(contained(|| 3), Ok(3));
        assert_eq!(contained(rayon::current_thread_index), Ok(None), "each run starts outside every pool");
        let silent = std::panic::take_hook();
        std::panic::set_hook(Box::new(|_| {}));
        let caught = contained(|| -> u32 { panic!("boom {}", 7) });
        std::panic::set_hook(silent);
        assert_eq!(caught, Err("panicked: boom 7".to_owned()));
    }
}
