-- simplephys
-- Entry point: spawns a physics actor (a plushie sprite) per screen and drives
-- it with a fixed-rate timer. Switchable at runtime from the right-click
-- context menu. Collide with all visible floating windows. On AwesomeWM
-- restart, freshly spawned bodies are unclipped out of the wibar / floating
-- clients before the first frame.

local gears = require("gears")
local awful = require("awful")
local wibox = require("wibox")
local Gio = require("lgi").Gio

local box = require("simplephys.box")
local physics = require("simplephys.physics")
local sprite = require("simplephys.sprite")

local module = {
    config = {},
    controllers = {},
    boxes = {},
    next_id = 1,   -- unique actor ids, so bookkeeping never relies on '#'
    current_sprite = {}, -- per-screen file name of the actor's current sprite
}

module.config = {
    size = 44,
    sprite_scale = 5,  -- uniform scale for the plushie sprite
    color = "#2ecc71",
    border_width = 0,
    border_color = "#ffffff", -- unused while border_width is 0

    fps = 120,
    gravity = physics.options.gravity,
    restitution = physics.options.restitution,
    damping = physics.options.damping,
    friction = physics.options.friction,

    -- Rolling behaviour on supported surfaces (floor contacts). The plushie
    -- is a sprite polygon body: it should roll naturally rather than lock
    -- to axis-aligned orientations and grind to a halt. no_snap disables
    -- the axis-aligned topple spring + hard freeze; the damping values
    -- below let it roll and coast, then settle into its stable pose
    -- (rest_damping 0.999 / slide_atten 0.5 previously let injected rolling
    -- energy persist almost forever, so the plushie appeared to
    -- self-accelerate or never stop rolling).
    no_snap = true,        -- disable the axis-aligned topple spring + hard freeze
    rest_damping = 0.98,   -- supported angular damping: rolling spin bleeds
                           -- off over ~1s instead of being preserved
    slide_atten = 2.0,     -- horizontal sliding decay while resting (was 0.5)
    tip_spring = 2,        -- very weak settle spring toward the stable pose
                           -- (was 24, and the settle code multiplied it by 5)
    spin_damping = 0.99,   -- angular air drag, stronger than the 0.995 default

    throw_multiplier = 1.0,
    throw_window = 0.12,
    toss_spin = 1.0,
    pend_damping = 4.5, -- how fast the held box stops swinging (1/s)

    grab_tab_len = 10,
    grab_tab_out = 5,

    -- The plushie sprite, painted instead of a coloured box. Either a bare
    -- file name (resolved against the sprite dir below), a full path, or a
    -- preloaded sprite object. The right-click context menu also lists every
    -- PNG in the sprite dir for one-click swapping; the swap scales each
    -- sprite to match the current body's size.
    sprite = "experimentplush.png",
    -- Directory scanned for the swap-sprite menu entries and bare-name
    -- config.sprite resolution. nil defaults to this module's own
    -- assets/sprites (resolved from init.lua's location, so it works
    -- regardless of where simplephys is installed).
    sprite_dir = nil,
}

-- Directory the module's own sprites live in: next to init.lua, so it works
-- regardless of where simplephys is installed.
local function default_sprite_dir()
    return (debug.getinfo(1, "S").source:match("@(.*/)") or "")
        .. "assets/sprites"
end

-- Resolve a config sprite value to a path: bare file names are looked up in
-- the sprite dir; absolute/relative paths and preloaded sprite objects pass
-- through unchanged.
local function resolve_sprite(path)
    if type(path) ~= "string" then return path end
    if path:match("^/") or path:match("^%.") or path:match("/") then
        return path
    end
    return (module.config.sprite_dir or default_sprite_dir()) .. "/" .. path
end

-- Sorted list of *.png file names in the sprite dir (config.sprite_dir
-- overrides the default). The swap-sprite menu rows are built from this.
local function list_sprite_pngs()
    local names = {}
    local dir = module.config.sprite_dir or default_sprite_dir()
    -- enumerate_children does not fail on a missing dir; next_file does, so
    -- the whole iteration is pcall'd (a missing dir simply yields no rows).
    local ok = pcall(function()
        local it = Gio.File.new_for_path(dir):enumerate_children("standard::name", 0, nil)
        local info = it:next_file()
        while info do
            local n = info:get_name()
            if n:match("%.png$") then names[#names + 1] = n end
            info = it:next_file()
        end
    end)
    if ok then table.sort(names) end
    return names
end

-- Build the right-click context menu actions for a screen's controller.
local function make_actions(screen)
    local actions = {
        { "Plushie",        function() module.set_mode(screen, "plushie") end },
        { "Reset position", function() module.reset(screen) end },
    }
    -- One row per PNG in the sprite dir: click to swap the actor's sprite
    -- live (the body keeps its position and motion). The current sprite is
    -- marked with a leading "*".
    local current = module.current_sprite[screen.index]
    for _, name in ipairs(list_sprite_pngs()) do
        local label = name:gsub("%.png$", "")
        actions[#actions + 1] = {
            (name == current and "* " or "") .. label,
            function() module.set_sprite(screen, name) end,
        }
    end
    return actions
end

-- Create a plushie actor (a single box with the sprite).
local function make_plushie(screen, actions)
    local cfg = setmetatable({ context_actions = actions },
                             { __index = module.config })
    -- Bare sprite names in the config are resolved against the sprite dir
    -- here, so box.new only ever sees a concrete path.
    cfg.sprite = resolve_sprite(module.config.sprite)
    local b = box.new(screen, cfg)
    b.last_tick = box.now()
    return b
end

-- Drive an actor with a fixed-rate timer. `actor:step(dt)` advances the
-- simulation. The main loop on a loaded machine may fire this timer far below
-- the configured rate. Physics must keep running in real time regardless, so
-- each callback accumulates the elapsed dt and consumes it in fixed-size
-- chunks (a classic fixed-timestep accumulator): the sim advances exactly
-- `fps` ticks per real second, and one slow frame just runs more chunks in
-- that callback. The accumulator is clamped so a multi-second stall cannot
-- spawn a battery of catch-up steps.
local function make_timer(actor, now_fn)
    actor.timer = gears.timer {
        timeout = 1 / module.config.fps,
        call_now = false,
    }
    local step_dt = 1 / module.config.fps
    actor._acc = 0
    actor.timer:connect_signal("timeout", function()
        local now = now_fn()
        local dt = now - actor.last_tick
        actor.last_tick = now
        if dt <= 0 or dt > 0.5 then
            -- Clock anomalies: drop the frame rather than replay garbage.
            actor._acc = 0
            return
        end
        actor._acc = math.min(actor._acc + dt, step_dt * 16)
        while actor._acc >= step_dt do
            actor:step(step_dt)
            actor._acc = actor._acc - step_dt
        end
    end)
    actor.timer:start()
end

-- Called from rc.lua:
--   awful.screen.connect_for_each_screen(function(s)
--       ...
--       simplephys.init(s)
--   end)
function module.init(screen)
    return module.set_mode(screen, "plushie")
end

-- Create the actor for `screen` (or tear down the previous one first), plant
-- it at the workarea centre, unclip it, and start its drive timer.
function module.set_mode(screen, mode)
    mode = mode or "plushie"
    local idx = screen.index
    local ctrl = module.controllers[idx]
    local actions = make_actions(screen)

    if ctrl and ctrl.actor then
        ctrl.actor:destroy()
        module.boxes[ctrl.box_index] = nil
    end

    local actor, now_fn, box_index
    actor = make_plushie(screen, actions)
    now_fn = box.now
    box_index = module.next_id
    module.next_id = box_index + 1
    module.boxes[box_index] = actor
    -- The menu's "*" marker tracks the actor's sprite from the start.
    module.current_sprite[idx] = (type(module.config.sprite) == "string"
        and module.config.sprite:match("[^/]+$")) or nil

    make_timer(actor, now_fn)
    actor.last_tick = now_fn()

    -- The plushie spawns (respawns at the centre) on its first tick; setting
    -- spawned=true and respawning eagerly keeps the first visible frame out
    -- of the wibar.
    actor.spawned = true
    actor:respawn()

    module.controllers[idx] = {
        screen = screen,
        actor = actor,
        mode = mode,
        box_index = box_index,
    }
    return actor
end

-- Reset the current actor's position (back to the workarea centre).
function module.reset(screen)
    local ctrl = module.controllers[screen.index]
    if ctrl and ctrl.actor and ctrl.actor.reset_position then
        ctrl.actor:reset_position()
    end
end

-- Swap the current actor's sprite to `name` (a PNG file name from the sprite
-- dir, or a path). The new sprite is scaled so its largest dimension matches
-- the current body's, keeping the on-screen size comparable; position, angle
-- and velocities carry over. The choice also becomes the default for future
-- actors on this screen (module.config.sprite).
function module.set_sprite(screen, name)
    local ctrl = module.controllers[screen.index]
    if not ctrl or not ctrl.actor then return end
    local path = resolve_sprite(name)
    -- Probe at scale 1 to learn the native size, then reload at the scale
    -- that matches the current body's largest dimension.
    local probe = sprite.load(path, 1)
    if not probe then
        print("[simplephys] sprite swap failed: " .. path)
        return
    end
    local target = math.max(ctrl.actor.w, ctrl.actor.h)
    local scale = target / math.max(probe.bw, probe.bh)
    local sp = sprite.load(path, scale)
    if not sp then
        print("[simplephys] sprite swap failed: " .. path)
        return
    end
    ctrl.actor:set_sprite(sp)
    module.config.sprite = path
    module.current_sprite[screen.index] = name
    -- Refresh the menu so the "*" marker follows the new sprite.
    ctrl.actor.context_actions = make_actions(screen)
end

-- ---------------------------------------------------------------------------
-- Fullscreen tracking: hide physics actors behind fullscreen windows.
-- When any client on a screen goes fullscreen, the actor's wiboxes are hidden
-- so they don't paint over the fullscreen client. When the last fullscreen
-- client on a screen leaves fullscreen (or is destroyed), the actor is shown
-- again.
-- ---------------------------------------------------------------------------

-- Returns true if any fullscreen client currently occupies the screen.
local function has_fullscreen_client(screen)
    for _, c in ipairs(client.get(screen)) do
        if c.fullscreen then return true end
    end
    return false
end

-- Show or hide the actor on `screen` based on whether a fullscreen client
-- covers it.
local function update_screen_fullscreen(screen)
    local idx = screen.index
    local ctrl = module.controllers[idx]
    if not ctrl or not ctrl.actor or not ctrl.actor.set_visible then
        return
    end
    ctrl.actor:set_visible(not has_fullscreen_client(screen))
end

-- Re-evaluate whenever any client's fullscreen property changes.
client.connect_signal("property::fullscreen", function(c)
    if c.screen then update_screen_fullscreen(c.screen) end
end)

-- Re-evaluate on focus changes (handles fullscreen client destruction
-- without a property::fullscreen event, e.g. the window is closed).
client.connect_signal("focus", function(c)
    if c.screen then update_screen_fullscreen(c.screen) end
end)

-- A fullscreen client that is closed still needs a re-evaluation: its
-- destruction may not fire property::fullscreen, and focus alone can be
-- unreliable when the last fullscreen window disappears.
client.connect_signal("unmanage", function(c)
    if c.screen then update_screen_fullscreen(c.screen) end
end)

-- A client can move to another screen; re-check both the old and new screen.
client.connect_signal("property::screen", function(c)
    if c.screen then update_screen_fullscreen(c.screen) end
end)

-- ---------------------------------------------------------------------------
-- Obstacle cache invalidation. box:obstacles() caches the collision set per
-- screen and only rebuilds it when invalidated (or every 0.5s as a safety
-- net). Any change that alters which windows are colliders / occluders must
-- mark the affected screen dirty so the cache is refreshed lazily instead of
-- being rescanned every physics frame.
-- ---------------------------------------------------------------------------
local function inv_obstacles(c)
    if c and c.screen then box.invalidate_obstacles(c.screen) end
end
client.connect_signal("property::geometry", inv_obstacles)
client.connect_signal("property::floating", inv_obstacles)
client.connect_signal("property::fullscreen", inv_obstacles)
client.connect_signal("property::maximized", inv_obstacles)
client.connect_signal("property::minimized", inv_obstacles)
client.connect_signal("property::hidden", inv_obstacles)
client.connect_signal("property::ontop", inv_obstacles)
client.connect_signal("property::screen", inv_obstacles)
client.connect_signal("raised", inv_obstacles)
client.connect_signal("lowered", inv_obstacles)
client.connect_signal("unmanage", inv_obstacles)
screen.connect_signal("property::workarea", function(s)
    box.invalidate_obstacles(s)
end)
screen.connect_signal("removed", function(s)
    box.drop_obstacles(s)
end)

return module
