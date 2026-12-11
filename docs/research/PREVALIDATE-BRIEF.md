# Pre-validation brief (shared by every pre-validation agent)

You are pre-validating one area of the design for **Kinetic**, a vehicle and machine building game in Rust. The aim is for its phase to start fast and right once the core stress gate passes. The goal is **world-class, real-world behaviour inside a hard performance budget.**

This is research, design review and Python prototyping only: **no product code and no cargo builds.** Work yourself; start no subagents.

## Context to read
- **Your area's design docs** in `/Volumes/External SSD/kinetic-rebuild/docs/design/`, named in your task. Also `consistency.md`, `lod.md` and `README.md` there.
- **The plan:** `/Volumes/External SSD/kinetic-rebuild/docs/PLAN.md`:
  - §17: the gate, an 8 ms sim budget at 60 fps on an Apple M4 (10 cores, 16 GB), and the 100× bar;
  - §17.6 and §17.6a: what counts as core, and what the first game faked or left shallow;
  - §25: the owner's answers.
- **The fidelity contract:** `docs/fidelity.md`, signed by the owner. It says what must be real.
- **Measured reality:**
  - `docs/decisions.md` §12–§25;
  - `/Volumes/External SSD/kinetic-research/SYNTHESIS.md`;
  - `spikes/reduced/RESULTS.md` (the Ω-batched reduced-coordinate solver the core is adopting; about 1 ms a step for a 360-body train);
  - `kernels-and-fleets.md`.
- **Earlier pre-validations, for the method and style:** `prevalidate-terrain-digging.md` and `prevalidate-tyres-tracks.md` in the same folder.
- **The core:** `/Volumes/External SSD/kinetic-rebuild/crates/`, read only.

## The trap to check first
Three earlier reports found design cost figures **2–40× too optimistic**, because they counted a model's arithmetic and left out solver rows, network solves, substeps, or the measured per-body and per-vehicle costs. **Check your area's budgets against measured numbers.**

## Answer, for your area
1. **Cost:** per item and per worst-case scene, at the real step rates, with and without LOD. Use operation counts priced from measured core numbers, plus timed Python or NumPy prototypes scaled honestly. Label everything an estimate.
2. **Fidelity:** will the chosen models give real behaviour, and world-class feel? Name the gaps against the fidelity contract and §17.6a.
3. **Stability and determinism:** stable at the real step rates, especially at the extremes (standstill, start-up, faults, very fast or very slow). Bit-identical on 1 and N threads (libm, fixed reduction order, no HashMap order, no wall-clock).
4. **Integration** with the reduced-coordinate core and the MNA networks (electrical, hydraulic, pneumatic, at 240 Hz): rows, ports, coupling stability.
5. **Prototypes** (`env -u HOME nice -n 10 python3`, each under 2 minutes) for the riskiest claims, checked against published data or closed forms. **Say when you reproduce reference data from memory,** so it gets verified before use.
6. **Recommendations:** the exact models, the build order, acceptance tests with tolerances, and **numbered corrections to the design docs** (file and section).

Cite public sources: textbooks, papers and standards, with authors, title and year.

## Hard rules
- **No cargo, just, rustc or builds.** An implementation agent is building in the repo, and the Mac has watchdog-reset under load.
- **Don't edit anything in `/Volumes/External SSD/kinetic-rebuild`.**
- Write only to `/Volumes/External SSD/kinetic-research/prevalidate-<area>.md`, with prototypes in `prevalidate-<area>/`.
- **Never search `target/`.** Use `rg` or `git grep`.
- **Clean room:** nothing from Stormworks, Anymaker or any other game. Copy no code, and use no GPL, LGPL or MPL.
- **Privacy:** no personal names, emails or user paths.
- **Run silent.**

## Reply
A one-paragraph verdict, the cost table, and the top design corrections.
