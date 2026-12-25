# Kinetic: the fast loop. `just ci` must stay under 2 minutes (plan, R13).

set shell := ["zsh", "-cu"]
export KINETIC_SILENT := "1"

# The packages whose tests `ci` leaves to `test-slow`: the labs, the scene benches and the coupling crates.
SLOW := "package(/^kn-lab-/) or package(kn-stress) or package(kn-forge) or package(/^kn-couple/)"

# `ci` alone is enough only for a change nothing slow depends on, such as documentation. For a change to the
# engine's own crates, run `test-dependents` for the crate you changed before you push: the labs, the scene benches
# and the coupling crates are built on kn-constraint, kn-physics, kn-contact, kn-implicit, kn-units and the rest,
# so a change there can break them without touching them. When in doubt, `test`; the gate's own runs use `test`.
# Everything a merge needs: format, lints, the quick test set, licences. 77 s warm (gate row W1).
ci: fmt-check lint test-quick licences

fmt-check:
    cargo fmt --all --check

lint:
    cargo clippy --workspace --all-targets -- -D warnings

# Every test there is, in one go: 4,058 of them, about forty minutes warm.
test:
    cargo nextest run --workspace --no-tests=pass

# The two filters are each other's complement, so every test is in exactly one of `test-quick` and `test-slow` and
# none is forgotten. The two minutes is a warm cache: from cold, building the test binaries alone takes 22 minutes.
# What `ci` runs: 2,293 tests in about a minute, measured 2026-12-25 on a four-core cloud machine.
test-quick:
    cargo nextest run --workspace --no-tests=pass -E 'not ({{SLOW}})'

# Forty minutes, of which the labs and the scene benches are 33 and the coupling crates 6. A push that changes what
# these are built on wants `test-dependents` for the crate it changed, or `test`, rather than this.
# The 1,765 tests `ci` leaves out, to run by hand before a push that changes these crates, and nightly.
test-slow:
    cargo nextest run --workspace --no-tests=pass -E '{{SLOW}}'

# Licences only: offline and quick (advisories are checked by GitHub's dependency alerts).
licences:
    cargo deny --offline check licenses bans

# While working: compile only, the fastest check.
check:
    cargo check --workspace

# One crate's tests while working on it.
test-crate crate:
    cargo nextest run -p {{crate}} --no-tests=pass

# `ci` leaves the labs, the scene benches and the coupling crates to `test-slow`, and they are built on the engine,
# so a change to kn-constraint, kn-physics, kn-contact, kn-implicit, kn-units and the like can break them without
# touching them. `just test-dependents kn-constraint` is 2,243 tests, kn-wear 1,228, kn-units all of them.
# Every test of every crate that depends on `crate`: run it for what you changed before you push.
test-dependents crate:
    cargo nextest run --workspace --no-tests=pass -E 'rdeps({{crate}})'

# The core stress gate's bench, optimised: every scene or one, at each scale, against its budget (kn-stress example
# `stress`; `just stress c 1,2 240 60`). Not part of `ci`.
stress *args:
    cargo run --release -p kn-stress --example stress -- {{args}}

# The terrain stress bench, optimised: the terrain scenes T1-T6 or one, at each scale, against their terrain-only
# budgets, the ledger checked every frame, and the hashes on one thread and ten (kn-stress example `terrain`;
# `just stress-terrain t1 1,2 600 60`). Not part of `ci`.
stress-terrain *args:
    cargo run --release -p kn-stress --example terrain -- {{args}}

# The machines stress bench, optimised: the machine scenes M1, M3, M4 and M5 or one, at each scale, against their
# budgets (machines.md section 5.2): the machines' share and the whole, average and worst, and peak memory
# (kn-stress example `machines`; `just stress-machines m3 1,2 300 60`). Not part of `ci`.
stress-machines *args:
    cargo run --release -p kn-stress --example machines -- {{args}}

# The forge (tool 40, plan 1.42), optimised: any stress scene of any design, a design's, or all, against its budget,
# with its hash, as text and JSON (`just forge list`; `just forge run t1 dw3 --scale 1,8 --check --json f.json`;
# `just forge hash all --frames 60`). Each run is contained: a scene that panics is reported and the rest go on.
# Not part of `ci`.
forge *args:
    cargo run --release -p kn-forge -- {{args}}

# The validation cases of docs/design/validation.md, the long ones too, compared with ngspice and SciPy where they are
# installed (`just validate hyd ac-03 --readings`; `just validate --list`). Not part of `ci`, which runs the quick ones.
validate *args:
    cargo run --release -p kn-validate -- {{args}}

# The fuzzer, optimised, for `minutes` (seeded and deterministic; prints each failure's seed). Not part of `ci`.
fuzz minutes first="1":
    cargo run --release -p kn-stress --example fuzz -- {{minutes}} {{first}}

# `count` seeds of each kind of random world, `seconds` of its time each (the quality gate's row S2: 600 and 100).
fuzz-long seconds="600" count="100" first="0":
    cargo run --release -p kn-stress --example fuzz -- long {{seconds}} {{count}} {{first}}

# Replays one fuzz seed.
fuzz-seed seed ways="0":
    cargo run --release -p kn-stress --example fuzz -- seed {{seed}} {{ways}}

# Play the game yourself (dynamic linking: changes relink in seconds).
run:
    KINETIC_SILENT=0 cargo run -p kinetic --features dev

# The agent player plays a script (see docs/agent-player.md).
play script:
    cargo build -p kinetic -p kn-play
    ./target/debug/kn-play {{script}}

# The flicker test (docs/design/look-stability.md section 4): films every bench of every lab, or one lab, or one bench, at
# the world's origin, 60 km from it and with nothing culled, and finds what flickers, what is drawn out of its place and
# what is left behind: `just flicker`, `just flicker terrain`,
# `just flicker terrain 3`, `just flicker --quick traction`. All of them take hours: `just flicker --on` goes on where a run
# that was stopped left off, for as long as the build is the same. `just flicker --played damage 2` presses every key on the bench
# instead and finds what stops the game or flickers after it. `just flicker --mashed 1` presses keys at random on
# every bench, drawing nothing. The page of what it found is target/flicker/index.html. The
# window stays in the background. Not part of `ci`.
flicker *args:
    cargo build -p kinetic -p kn-visual-check
    RUST_LOG=error ./target/debug/kn-visual-check {{args}}

# The owner's build: an optimised Kinetic.app in ~/Applications, signed for this Mac, with its build stamp.
app:
    cargo build --profile dist -p kinetic
    rm -rf "$HOME/Applications/Kinetic.app"
    mkdir -p "$HOME/Applications/Kinetic.app/Contents/MacOS"
    cp target/dist/kinetic "$HOME/Applications/Kinetic.app/Contents/MacOS/kinetic"
    cp tools/app/Info.plist "$HOME/Applications/Kinetic.app/Contents/Info.plist"
    codesign --force --sign - "$HOME/Applications/Kinetic.app"
