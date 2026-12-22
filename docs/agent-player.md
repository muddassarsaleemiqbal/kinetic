# The agent player

The agent player plays the game as a person does, so work goes on while the owner is away (plan, section 13.3).

## What it can do

Only what a person's hands and eyes can:
- **In:** keys pressed and released, the pointer moved, the mouse moved while captured (looking around), buttons
  pressed and released, and the wheel turned. Each becomes the same input message the window system makes from a
  real keyboard or mouse, written before the game's input systems run. The game cannot tell it from a person.
- **Out:** screenshots of what the window shows, saved as PNG files: the scene, the HUD, the overlay and the stamp,
  pixel for pixel as a person sees them.

There is no command that reads or changes the game's state (positions, values, teleports). `crates/kn-agent` defines
the protocol, and its test checks that such a command is refused; `crates/kn-agent-host` is the game's side of the
link and `tools/kn-play` the agent player's. Never add one: anything the agent player can do must be something a
player can do.

## Running it

```sh
just play scratch/play/first.jsonl
```

`kn-play` starts the game silently with `--agent 127.0.0.1:47011`, connects, sends each command and prints each
reply. A script is one JSON command per line; `#` starts a comment:

```text
{"cmd":"wait","frames":120}
{"cmd":"screenshot","path":"scratch/play/open.png"}
{"cmd":"key","code":"F3","down":true}
{"cmd":"key","code":"F3","down":false}
{"cmd":"mouse_move","x":640,"y":360}
{"cmd":"mouse_button","button":"left","down":true}
{"cmd":"mouse_button","button":"left","down":false}
{"cmd":"wheel","lines":-1}
{"cmd":"mouse_motion","dx":40,"dy":0}
{"cmd":"record","frames":96,"path":"scratch/play/glide","dx":-0.6}
{"cmd":"together","steps":[{"cmd":"key","code":"KeyD","down":true},{"cmd":"wait","frames":30},{"cmd":"key","code":"KeyD","down":false}]}
```

- **`record`** films the next so many frames in a row, one PNG each, as a person's own screen recorder would. The mouse
  may go on moving by the same amount each frame (`dx`, `dy`), as a hand turning steadily does. While it films, the
  game's clock moves exactly a sixtieth of a second a frame, however long saving takes.
- **`together`** is one practised movement: each step on the frame after the last, answered once at its end, so the same
  movement takes the same frames every time.
- **`--steady`** (to `kn-play` and the game) keeps that exact clock for the whole run and waits for nothing: the same
  script then gives the same frames on any machine, as fast as it can draw them. **`--far 60000`** stands the lab that
  many metres from the world's origin. **`kinetic --benches`** prints every lab's benches and the keys that show them.

In every lab `Space` holds the bench still while the camera flies (`.` then lets one beat go by), `,` slows its clock by
half, down to 1/32, and `.` brings it back, `F4` clears every panel off the picture (the build stamp
stays), and `Alt` flies four times slower.

**`just flicker`** films every bench of every lab this way and finds what flickers
([`look-stability.md`](design/look-stability.md) §4).

**The window stays out of the way** (owner, 2026-12-10):
- The game draws into a picture of its own (an offscreen image the window's size, at its scale factor). The window
  shows that picture one pixel to one pixel, and screenshots are taken from the picture, never from the window. So a
  covered, unfocused or offscreen window still gives true screenshots. macOS keeps no picture of a covered window,
  and screenshots taken from the window came out black.
- The interface is drawn into the same picture. The mouse picks on it at the point the window shows it, so hovering,
  clicking a button and point-and-read work as they do on the window.
- The window opens unfocused, below every other window (`AlwaysOnBottom`), on the second display: the first display
  that is not the main one, or the one `KINETIC_MONITOR=<index>` names (winit's order). It is never activated, never
  comes to the front and covers nothing. To watch a run, move the windows above it aside.
- `kn-play` starts the game as a background app, so it has no Dock icon and no menu bar. It does this by
  hard-linking the game's program into a small bundle whose `Info.plist` sets `LSUIElement`. Bevy does not expose
  winit's activation policy, and winit leaves it to the bundle. Where a hard link cannot be made, the game keeps its
  icon and `kn-play` says so.
- Frames come at 60 a second, as on a person's display, whether the window is seen or covered. A covered window is
  not held to the display's refresh, and its frames ran at about 400 a second, which changed what a `wait` of so
  many frames meant.
- The agent player never moves the system's pointer. Its pointer moves are window messages only, so the person at
  the Mac keeps theirs.

Never run the game in the foreground for automated work.

Key names are Bevy's physical key codes: `KeyW`, `Digit1`, `Space`, `Enter`, `Escape`, `ShiftLeft`, `ArrowUp`,
`F3` and so on.

## What it looks for

Every screenshot is looked at. It checks for:
- a mesh stretched, flickering, floating, missing or inside out;
- light leaks and holes in the terrain;
- parts passing through each other;
- a vehicle shaking;
- a control that does nothing;
- wrong text or values on screens;
- the frame rate in the overlay (F3) dropping.

## What it reports

Each problem becomes a GitHub issue with:
- the build stamp (bottom-right of every screenshot);
- the steps;
- the screenshots;
- what was expected and what happened.

It replays each fix before the issue is closed.
