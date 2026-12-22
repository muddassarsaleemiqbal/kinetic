# A new lab

What a lab shares with the others, so that it holds still, moves evenly and is watched from its first day. The shortest
example is [`kn-lab-stress`](../crates/kn-lab-stress).

## The crate

`crates/kn-lab-NAME`, game layer: a line in `crates/kn-guard/layers.txt` and in the README's crate map, an entry in `LABS`
in `apps/kinetic/src/main.rs`. Its physics lives in `kn-stress` or lower, never in the lab.

| File | Holds |
| --- | --- |
| `benches.rs` | `benches()`: each bench's name and the keys that show it from the lab's start, made from the same lists its keys step through. `just flicker` then watches it |
| `sim.rs` | The lab's state (`Lab`), its keys, building a bench, and `step`: one beat of the world |
| `look.rs` | `frame`: the camera put before a bench just built; `show`: which bodies there are and where |
| `panel.rs` | The readings (`kn_shell::text` for what the font can spell) |
| `plugin.rs` | The order of the systems |

## The rules, and what keeps them

They come from [`design/look-stability.md`](design/look-stability.md) §3; `kn-shell` does the work.

- **Add `LabPlugin`.** It gives the stage, the beats, `Space` (hold), `,` and `.` (slower, faster), and, with the shell's overlay, `F3` and `F4`.
- **The world steps in `FixedUpdate`**, one beat of a sixtieth of a second a run, four solver steps; what moves drawn things or
  carries the camera runs after it, in the same chain. Keys, building a bench, panels and the free camera are in `Update`.
  Nothing counts pictures to tell the time.
- **Places are `kn_shell::Placed`, in `f64`,** in the lab's own coordinates. No `Transform` is written and no position is
  narrowed by hand (`kn-guard` refuses both). A mesh made of world points is made from its own corner.
- **Bodies are drawn by `Cast`:** `cast.show(bodies, dress)` after each beat, with every body there is; it spawns, moves and
  takes away. `cast.clear()` when another bench is built. A mesh that changes is put on with `cast.wear`, and ground or water
  laid with `cast.lay`: never despawned and spawned again.
- **A camera that follows** is moved with `flyer.carry(way)`; `flyer.aim(eye, target)` puts it somewhere else.
- **Lines and rings** (`Gizmos`) are drawn where they are at the picture's moment: `Moment::between`, then `Stage::point`.
- **Two surfaces never lie in one plane.** A mark on a floor is at least half a millimetre over it for a lab, and part of its
  material in the game.

## Before it is pushed

`just flicker NAME`, clean on every bench: near and 60 km out, held, sliding by and running, nothing left behind.
