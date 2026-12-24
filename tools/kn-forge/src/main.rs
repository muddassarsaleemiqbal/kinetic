//! `kn-forge`: the game's command line, headless (plan 1.42, tool 40). `kn-forge help` lists its commands.

use std::process::ExitCode;

/// The game's allocator, so that the forge measures what the game has (decisions §1375).
#[global_allocator]
static ALLOCATOR: mimalloc::MiMalloc = mimalloc::MiMalloc;

fn main() -> ExitCode {
    // A panic, contained or not, leaves a report (plan §22.4), named on standard error and beside the run's fault.
    kn_crash::install(kn_crash::default_dir(), kn_forge::STAMP, "kn-forge");
    kn_forge::cli::main(std::env::args().skip(1).collect())
}
