# simplephys

A physics toy for AwesomeWM: a plushie sprite that lives on top of your
floating windows and rolls, tumbles and collides with them. Grab it with
the mouse and fling it around.

## Features

- **2D physics** — SAT collision against every visible floating window and
  the workarea bounds (the bottom edge acts as the floor). Fixed-timestep
  simulation at 120 fps with an accumulator, so the sim stays in real time
  even when the compositor stalls.
- **Sprite bodies** — a PNG sprite collides as the convex hull (DOP) of its
  opaque pixels, and the sprite's alpha channel doubles as the window shape
  mask: the plushie renders as its exact silhouette, transparent holes
  included, with NEAREST filtering for crisp pixel-art.
- **Sprite swapping** — every PNG in the sprite dir appears in the
  right-click menu; clicking swaps the hull and paint live, scaled to match
  the current body's size. The choice becomes the default on that screen.
- **Context menu** — re-create the plushie, reset its position, or swap
  sprites.
- **Fullscreen-aware** — the plushie hides whenever a fullscreen client
  covers the screen and reappears when it closes.
- **Headless test suite** — 20 checks that run on plain Lua *and* LuaJIT.

## Requirements

- AwesomeWM 4.3+ (needs `gears`, `awful`, `wibox`)
- `lgi` with cairo and GIO/GLib — already present on most distro Awesome
  packages
- LuaJIT (standard Awesome build) or the bundled C Lua 5.3/5.4

## Installation

The module is required as `simplephys.*`, so it must live in a directory
named `simplephys` on Awesome's module path — the standard spot is inside
your config dir:

```sh
git clone https://github.com/voznyiarsen/awesomewm-thesilly ~/.config/awesome/simplephys
```

Or copy/symlink the repository contents into
`~/.config/awesome/simplephys/` (keeping the layout: `init.lua` at the
top level, `assets/` beside it).

## Usage

Require it and start one actor per screen from your `rc.lua`:

```lua
local simplephys = require("simplephys")

awful.screen.connect_for_each_screen(function(s)
    -- ... your other per-screen setup ...
    simplephys.init(s)
end)
```

### Controls

- **Left-click and drag** — grab the plushie (click the centre to pick it
  up, an edge to grab and spin it). Move the mouse fast and release to
  throw it; the swing rate and cursor velocity become spin and throw
  velocity.
- **Right-click** — context menu:
  - `Plushie` — re-create the plushie at the workarea centre
  - `Reset position` — drop it back at the workarea centre
  - `* <sprite>` — swap to that sprite (the `*` marks the current one)

### Configuration

Tweak `simplephys.config` after requiring (the defaults are shown):

```lua
simplephys.config.sprite = "experimentplush.png" -- bare name, path, or preloaded sprite
simplephys.config.sprite_dir = nil               -- PNG dir for the menu; nil = module's assets/sprites
simplephys.config.size = 44                      -- coloured-fallback box size
simplephys.config.sprite_scale = 5               -- uniform sprite scale
simplephys.config.color = "#2ecc71"              -- coloured-fallback colour
simplephys.config.fps = 120                      -- physics tick rate

-- Physics tuning (see physics.lua options for full list)
simplephys.config.gravity = physics.options.gravity
simplephys.config.restitution = physics.options.restitution
simplephys.config.damping = physics.options.damping
simplephys.config.friction = physics.options.friction

-- Rolling behaviour (sprite bodies): the plushie rolls and coasts, then
-- settles into its stable pose instead of snapping axis-aligned.
simplephys.config.no_snap = true
simplephys.config.rest_damping = 0.98   -- supported angular damping (~1s roll-out)
simplephys.config.slide_atten = 2.0     -- horizontal sliding decay while resting
simplephys.config.tip_spring = 2        -- settle-spring strength toward the stable pose
simplephys.config.spin_damping = 0.99   -- angular air drag

-- Throwing / holding
simplephys.config.throw_multiplier = 1.0
simplephys.config.throw_window = 0.12
simplephys.config.toss_spin = 1.0
simplephys.config.pend_damping = 4.5   -- how fast a held plushie stops swinging (1/s)

-- Grab handle
simplephys.config.grab_tab_len = 10
simplephys.config.grab_tab_out = 5
```

### Adding your own sprites

Drop a PNG into `simplephys/assets/sprites/` (or the dir you set in
`sprite_dir`) and re-create the plushie — right-click it and pick
`Plushie`, or restart Awesome — the new sprite shows up in the menu.

How it behaves as a physics body:

- The collision shape is the **convex hull of the opaque pixels**. Make
  sure the sprite's silhouette is a single connected blob; separate parts
  (ears, limbs) are bridged by the convex hull.
- Transparent regions are visual holes only — they don't affect collision.
- A PNG with **no opaque pixels at all** is rejected (fallback: coloured
  box with a warning).
- Small sprites scale up crisp thanks to NEAREST filtering; pick a
  `sprite_scale` that suits your art.

### API

- `simplephys.init(screen)` — start an actor on a screen (calls `set_mode`)
- `simplephys.set_mode(screen, "plushie")` — (re)create the actor
- `simplephys.reset(screen)` — reset position to the workarea centre
- `simplephys.set_sprite(screen, name)` — swap the sprite (PNG file name
  or path); scaled to the current body's size, motion carries over

## Running the tests

From the repository root:

```sh
luajit tests/run.lua
# or
lua tests/run.lua
```

The suite exercises the physics engine (collision, rolling, settle,
energy-injection regressions), the sprite hull builder and carving —
20 checks, no display needed.