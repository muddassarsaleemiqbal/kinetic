# Kinetic: rules for agents and contributors

The plan is the source of truth: [`docs/PLAN.md`](docs/PLAN.md). Read the section for the system you work on. A
decision that changes the plan goes into the plan itself, with a one-line note in `docs/decisions.md`.

## The loop must stay fast

In the first game, running the whole test suite and other checks took about 70 % of the working time. Never again.
- **While working:** `just check` (compile only), plus `just test-crate <crate>` for the crate you changed. Nothing
  wider.
- **Before a push:** `just ci`, once. It must stay under 2 minutes. If it grows past that, making it fast again comes
  before anything else.
- **Never** run app-boot tests, glitch sweeps, sound renders or long play sessions in CI. Run them by hand, only when
  their area changed.
- **Tests:**
  - only the simulation core and each behaviour component's physics get tests: a few each, against a hand
    calculation or a published reference within a stated tolerance;
  - no tests for ready-built vehicles, missions or content: those are checked by playing;
  - no recorded ("golden") traces;
  - no test for what the types or a load-time check already guarantee.
- A failing test is fixed or deliberately deleted, saying why. It is never switched off.

## Core first, bug-free (plan, section 13)

- A core system (solver, networks, terrain, builder, renderer) is built on only when it has zero open issues, its few
  tests pass, it holds its budget in the overlay, and it has passed its lab.
- A bug in anything finished is fixed before any new feature work.
- One agent at a time through Phases 0-3. Every claim to the owner is verified: a hash checked, a figure measured, a
  screenshot looked at.

## The agent player (plan, 13.3)

The owner is often away. The agent player plays every landed step as a person would: it sends only keys and mouse
input (`kn-agent` has no command that reads or changes game state, and must never get one) and sees only screenshots.
See [`docs/agent-player.md`](docs/agent-player.md). Problems it finds become GitHub issues with the build stamp,
steps, screenshots, expected and actual.

## Non-negotiable

0. **Silent.** Every automated run of the game sets `KINETIC_SILENT=1` (the `justfile` does). Never open the audio
   device unless the owner asks.
1. **The builder is the only way vehicles are made** (R1). No vehicle-specific code, mesh, script, layout generator
   or baked route. A part is generic, never named after a vehicle.
2. **Clean room.** No code, data, mesh, texture, sound, formula or part name from any other game, nothing derived from
   decompiling one. Physics models cite public sources (textbooks, papers, standards) in their doc comments.
3. **Licences.** Our code: MIT OR Apache-2.0. Assets, world data, content and the name: reserved
   (`ASSETS-LICENSE.md`). Dependencies must pass `deny.toml`: permissive only, never GPL, LGPL, AGPL or MPL.
4. **Safe Rust.** `unsafe_code` is forbidden workspace-wide, except in the audited boundary crates below. Lints are
   denied; suppress only with `#[expect(lint, reason = "...")]`. **Audited boundary crates** (each small, its `unsafe`
   reviewed, safe to its callers; `docs/design/consistency.md` §6, `docs/decisions.md` §27):
   - `kn-luau`: the Luau virtual machine through `mlua` (plan 6.4);
   - `kn-platform-mac`: thread QoS, the activity assertion and MetalFX (`docs/design/rendering.md` §6.1).
   A crate joins this list only by a recorded decision, in the same commit that adds it.
5. **No panics in library code:** no `unwrap`, `expect`, `panic!`, indexing or `as` casts outside tests.
6. **Units everywhere** once `kn-units` exists: physical values are unit types, never bare `f64`, in public APIs.
7. **Determinism in the simulation:** `libm` for transcendental functions, no hash-map iteration order, no wall-clock
   time.
8. **Parts register themselves** (R5): no central enum or hand-kept list that every new part edits.
9. **Deep crates, feature folders, small files** (owner; plan section 19):
   - one crate per subsystem, and big subsystems split into several crates in strict layers: foundation, then
     solvers with no Bevy, then game crates with Bevy, then apps;
   - dependencies only point down;
   - a new subsystem is a new crate;
   - inside a crate, code goes in feature folders, never `utils`/`types` files.
   **Small files:** about 400 lines as the target and 800 as the limit; functions under 100 lines (clippy enforces).
   Group by feature, not by type. Roots (`main.rs`, `lib.rs`, a folder's root file) hold only docs, `mod` lines and
   re-exports.
   **The layers are checked:** `crates/kn-guard/layers.txt` gives every crate a group and a rank, and `just ci`
   fails when a crate depends on its own rank or above, on a group its own may not use, or on Bevy outside the game
   and the app, or when a crate is missing from the table. A new crate gets a line there; the crate map is in
   `README.md`. The app (`apps/kinetic`) is only `main.rs` and the build stamp.
10. **Mac only for now, portable code.** Graphics are tuned for the owner's Mac (M4, 16 GB, 1080p) at High, 60 fps.

## Machine

- One heavy build at a time, at low priority: `source ~/.kinetic-agent/env.sh` (on the development machine) caps jobs and sets the
  silent flag and a scratch `HOME`.
- **Agent runs of the game stay in the background** (owner, 2026-12-10): `--agent` (what `kn-play` and `just play`
  pass) opens the window unfocused, below every other window, on the second display (`KINETIC_MONITOR=<index>` picks
  another), so it never takes focus, comes to the front or covers anything. `kn-play` runs it without a Dock icon.
  The game draws into an offscreen picture and screenshots come from it, so a covered window still gives true
  screenshots. Never run the game in the foreground for automated work.
- Delete a worktree and its `target/` when its branch merges. Stop and clean up if the SSD passes 80 % full.

## Work

- Trunk-based on `main`. Small, focused commits. `just ci` before every push (the pre-push hook runs it).
- Bugs and tasks are GitHub issues with a label per core system.
- A new lab: [`docs/new-lab.md`](docs/new-lab.md). A change to what a lab draws: `just flicker NAME`, clean.
