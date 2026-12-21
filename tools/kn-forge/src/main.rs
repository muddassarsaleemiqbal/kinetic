//! `kn-forge`: the game's command line, headless (plan 1.42, tool 40). `kn-forge help` lists its commands.

use std::process::ExitCode;

fn main() -> ExitCode {
    kn_forge::cli::main(std::env::args().skip(1).collect())
}
