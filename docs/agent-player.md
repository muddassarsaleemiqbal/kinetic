# The agent player

The agent player plays the game as a person does, so work goes on while the owner is away (plan, section 13.3).

## What it can do

Only what a person's hands and eyes can:
- **In:** keys pressed and released, the pointer moved, the mouse moved while captured (looking around), buttons
  pressed and released, and the wheel turned. Each becomes the same input message the window system makes from a
  real keyboard or mouse, written before the game's input systems run. The game cannot tell it from a person.
- **Out:** screenshots of the window, saved as PNG files.

There is no command that reads or changes the game's state (positions, values, teleports). `crates/kn-agent` defines
the protocol, and its test checks that such a command is refused. Never add one: anything the agent player can do
must be something a player can do.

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
```

**The window stays out of the way** (owner, 2026-12-10). With `--agent` the window opens unfocused, so the app is
never activated and never comes to the front, and it is centred on the second display: the first one that is not
the main display, or the one `KINETIC_MONITOR=<index>` names (winit's order). With one display it opens where macOS
puts it, still unfocused. It updates continuously while unfocused (`WinitSettings::continuous`), so screenshots and
step times are those of a running game. The game's icon still shows in the Dock while it runs. A window covered by
others on its display gives black screenshots (the game still runs): replay the script when it is uncovered. Never run the game in
the foreground for automated work.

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
