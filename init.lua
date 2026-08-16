-- simplephys
-- Entry point: spawns a physics actor (a plushie sprite) per screen and drives
-- it with a fixed-rate timer. Switchable at runtime from the right-click
-- context menu. Collide with all visible floating windows. On AwesomeWM
-- restart, freshly spawned bodies are unclipped out of the wibar / floating
-- clients before the first frame.

local gears = require("gears")
local awful = require("awful")
local wibox = require("wibox")
local lgi = require("lgi")
local Gio = lgi.Gio
local GLib = lgi.GLib

local box = require("simplephys.box")
local physics = require("simplephys.physics")
local sprite = require("simplephys.sprite")

local module = {
    config = {},
    controllers = {},
    boxes = {},
    next_id = 1,   -- unique actor ids, so bookkeeping never relies on '#'
    current_sprite = {}, -- per-screen file name of the actor's current sprite
    current_sprite_path = {}, -- per-screen resolved path of the current sprite
    current_default_scale = {}, -- per-screen scale the sprite was selected at
    sprite_page = {},    -- per-screen current page of the paged sprite menu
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
    -- Grabs within this fraction of the body's inner radius pin the body to
    -- the cursor instead of hanging it as a pendulum.
    grab_center_ratio = 0.15,

    -- Integration/collision tunables that used to be hardcoded. All of them
    -- also have defaults in physics.options / box.lua, so setting them here is
    -- optional; they are listed to make them discoverable.
    wall_thickness = 8,        -- px thickness of the screen-edge walls
    obstacle_cache_ttl = 0.5,  -- s between forced obstacle rescans
    unclip_push = 90,          -- px/s ejection shove for a wedged body
    -- Context menu metrics (the menu wraps into columns to stay on screen).
    menu_row_h = 26,
    menu_width = 190,
    -- Compact sprite selection: only this many PNGs are listed per menu
    -- page, with Prev/Next entries to walk the rest, so a folder with many
    -- sprites stays a small, reachable menu.
    menu_sprites_per_page = 12,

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
--
-- The result is cached for `sprite_list_ttl` seconds: the list is rebuilt on
-- every right-click, and a directory scan (one Gio call per entry) in the
-- middle of opening a menu is a visible stall once the folder holds more than a
-- handful of sprites.
local sprite_list_cache, sprite_list_time = nil, -math.huge
local sprite_list_ttl = 5

local function scan_sprite_pngs()
    local names = {}
    local dir = module.config.sprite_dir or default_sprite_dir()
    -- enumerate_children does not fail on a missing dir; next_file does, so
    -- the whole iteration is pcall'd (a missing dir simply yields no rows).
    local it
    local ok = pcall(function()
        it = Gio.File.new_for_path(dir):enumerate_children("standard::name", 0, nil)
        local info = it:next_file()
        while info do
            local n = info:get_name()
            -- Case-insensitive: .PNG files are PNGs too.
            if n:lower():match("%.png$") then names[#names + 1] = n end
            info = it:next_file()
        end
    end)
    -- Close the enumerator whether or not the walk succeeded: it holds an open
    -- directory handle until GC otherwise, and on an error path GC is the only
    -- thing that would ever have closed it.
    if it then pcall(function() it:close() end) end
    if ok then table.sort(names) end
    return names
end

local function list_sprite_pngs()
    local t = (GLib.get_monotonic_time and GLib.get_monotonic_time() / 1e6)
              or os.time()
    if not sprite_list_cache or (t - sprite_list_time) > sprite_list_ttl then
        sprite_list_cache = scan_sprite_pngs()
        sprite_list_time = t
    end
    return sprite_list_cache
end

-- Forget the cached directory listing (used when the sprite dir is changed at
-- runtime, so the next menu reflects it immediately).
function module.rescan_sprites()
    sprite_list_cache = nil
    sprite.clear_cache()
end

-- Two-level drill-down menu. The right-click root menu (make_actions) is a
-- compact list whose two sprite/scale entries open submenus: a paginated
-- sprite picker (make_sprite_menu) and a scale picker (make_scale_menu).
-- Submenus are shown through box:show_submenu, which stashes a one-shot
-- item list in place of the normal context actions.

local make_actions, make_sprite_menu, make_scale_menu
local open_root_menu, open_submenu, open_sprite_menu, open_scale_menu

local function get_actor(screen)
    local ctrl = module.controllers[screen and screen.index]
    return ctrl and ctrl.actor
end

-- Quantize scales so sprite.load_cached is not flooded with almost-identical
-- floating-point keys, and clamp to a sane range.
local function clamp_scale(s)
    if type(s) ~= "number" or s ~= s or s <= 0 then
        return 1
    end
    s = math.floor(s * 1000 + 0.5) / 1000
    return math.max(0.05, math.min(64, s))
end

-- Reload the sprite at `scale` and swap it onto the actor. Used by every
-- scale action so the collision hull, bbox, wibox size, shape mask and
-- background image all update together (never scale the wibox alone).
local function apply_scaled_sprite(screen, path, scale)
    local ctrl = module.controllers[screen.index]
    if not ctrl or not ctrl.actor or type(path) ~= "string" then
        return false
    end
    scale = clamp_scale(scale)
    local sp, err = sprite.load_cached(path, scale)
    if not sp then
        print("[simplephys] sprite scale failed: " .. tostring(path)
              .. " (" .. tostring(err) .. ")")
        return false
    end
    ctrl.actor:set_sprite(sp)
    module.config.sprite = path
    module.config.sprite_scale = scale
    physics.invalidate_options()
    return true
end

function module.scale_sprite(screen, factor)
    local idx = screen.index
    local ctrl = module.controllers[idx]
    local path = module.current_sprite_path[idx]
    if not ctrl or not ctrl.actor or not path then return false end
    local cur = (ctrl.actor.sprite and ctrl.actor.sprite.scale)
        or module.config.sprite_scale or 1
    return apply_scaled_sprite(screen, path, cur * factor)
end

function module.reset_sprite_scale(screen)
    local idx = screen.index
    local ctrl = module.controllers[idx]
    local path = module.current_sprite_path[idx]
    if not ctrl or not ctrl.actor or not path then return false end
    local def = module.current_default_scale[idx]
        or (ctrl.actor.sprite and ctrl.actor.sprite.scale)
        or module.config.sprite_scale or 1
    return apply_scaled_sprite(screen, path, def)
end

function module.set_sprite_scale_percent(screen, pct)
    local idx = screen.index
    local ctrl = module.controllers[idx]
    local path = module.current_sprite_path[idx]
    if not ctrl or not ctrl.actor or not path then return false end
    local def = module.current_default_scale[idx]
        or (ctrl.actor.sprite and ctrl.actor.sprite.scale)
        or module.config.sprite_scale or 1
    return apply_scaled_sprite(screen, path, def * (pct / 100))
end

-- Open a submenu (one-shot item list) or the root menu via the actor.
function open_submenu(screen, items)
    local actor = get_actor(screen)
    if not actor then return end
    actor:show_submenu(items)
end

function open_root_menu(screen)
    local actor = get_actor(screen)
    if not actor then return end
    if actor._menu then actor:close_menu() end
    actor:show_menu()
end

function open_sprite_menu(screen)
    open_submenu(screen, make_sprite_menu(screen))
end

function open_scale_menu(screen)
    open_submenu(screen, make_scale_menu(screen))
end

-- Paginated sprite picker (one level deep from the root menu).
function make_sprite_menu(screen)
    local idx = screen.index
    local names = list_sprite_pngs()
    local per_page = module.config.menu_sprites_per_page or 12
    local pages = math.max(1, math.ceil(#names / per_page))
    local page = module.sprite_page[idx] or 1
    if page > pages then page = pages end
    if page < 1 then page = 1 end
    module.sprite_page[idx] = page

    local actions = {
        { "← Back", function() open_root_menu(screen) end },
    }

    if #names == 0 then
        actions[#actions + 1] = { "  (no sprites found)", function() end }
        return actions
    end

    actions[#actions + 1] = {
        string.format("Page %d/%d", page, pages),
        function() end,
    }

    if pages > 1 then
        actions[#actions + 1] = {
            "‹ Prev",
            function()
                module.sprite_page[idx] = ((page - 2) % pages) + 1
                open_sprite_menu(screen)
            end,
        }
    end

    local current = module.current_sprite[idx]
    local first = (page - 1) * per_page + 1
    local last = math.min(#names, first + per_page - 1)
    for i = first, last do
        local name = names[i]
        local label = name:match("^(.*)%.png$") or name
        actions[#actions + 1] = {
            (name == current and "✓ " or "  ") .. label,
            function() module.set_sprite(screen, name) end,
        }
    end

    if pages > 1 then
        actions[#actions + 1] = {
            "Next ›",
            function()
                module.sprite_page[idx] = (page % pages) + 1
                open_sprite_menu(screen)
            end,
        }
    end

    return actions
end

-- Scale picker (one level deep from the root menu). Scaling reloads the
-- sprite at a new scale and swaps it onto the actor, so everything updates.
function make_scale_menu(screen)
    local idx = screen.index
    local actor = get_actor(screen)
    local path = module.current_sprite_path[idx]

    local actions = {
        { "← Back", function() open_root_menu(screen) end },
    }

    if not actor or not actor.sprite or not path then
        actions[#actions + 1] = { "  Scaling unavailable", function() end }
        return actions
    end

    local cur = actor.sprite.scale or module.config.sprite_scale or 1
    local def = module.current_default_scale[idx] or cur
    if def <= 0 then def = 1 end
    local pct = math.floor((cur / def) * 100 + 0.5)

    actions[#actions + 1] = {
        string.format("Current: %d%%", pct),
        function() end,
    }

    local function row(label, fn)
        actions[#actions + 1] = {
            label,
            function()
                fn()
                -- Reopen so the user can click repeatedly and the
                -- "Current: %" label updates.
                open_scale_menu(screen)
            end,
        }
    end

    row("Scale up (+10%)",   function() module.scale_sprite(screen, 1.10) end)
    row("Scale down (-10%)", function() module.scale_sprite(screen, 1 / 1.10) end)
    row("Double size",       function() module.scale_sprite(screen, 2.0) end)
    row("Half size",         function() module.scale_sprite(screen, 0.5) end)
    row("Reset scale",       function() module.reset_sprite_scale(screen) end)
    row("50%",  function() module.set_sprite_scale_percent(screen, 50) end)
    row("100%", function() module.set_sprite_scale_percent(screen, 100) end)
    row("150%", function() module.set_sprite_scale_percent(screen, 150) end)
    row("200%", function() module.set_sprite_scale_percent(screen, 200) end)

    return actions
end

-- Root right-click menu: a compact list whose two sprite/scale entries open
-- the drill-down submenus above.
function make_actions(screen)
    local idx = screen.index
    local actor = get_actor(screen)
    local current_sprite = module.current_sprite[idx] or "none"
    local scale_label = "Scale"
    if actor and actor.sprite and actor.sprite.scale then
        local def = module.current_default_scale[idx]
        if def and def > 0 then
            local pct = math.floor((actor.sprite.scale / def) * 100 + 0.5)
            scale_label = string.format("Scale: %d%%", pct)
        end
    end
    return {
        { "Plushie",        function() module.set_mode(screen, "plushie") end },
        { "Reset position", function() module.reset(screen) end },
        { "Sprite: " .. current_sprite .. " ▸", function() open_sprite_menu(screen) end },
        { scale_label .. " ▸",                function() open_scale_menu(screen) end },
    }
end

-- Create a plushie actor (a single box with the sprite). The context menu is
-- rebuilt lazily on open via get_context_actions, so it always reflects the
-- current sprite directory and current-sprite marker.
local function make_plushie(screen)
    local cfg = setmetatable({
        get_context_actions = function()
            return make_actions(screen)
        end,
    }, { __index = module.config })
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

-- Fullscreen visibility tracking is defined further down (it needs the
-- controller table), but set_mode has to call it the moment it creates an
-- actor, so forward-declare it here.
local update_screen_fullscreen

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

    if ctrl and ctrl.actor then
        ctrl.actor:destroy()
        module.boxes[ctrl.box_index] = nil
    end

    local actor, now_fn, box_index
    actor = make_plushie(screen)
    now_fn = box.now
    box_index = module.next_id
    module.next_id = box_index + 1
    module.boxes[box_index] = actor
    -- The menu's "*" marker tracks the actor's sprite from the start.
    module.current_sprite[idx] = (type(module.config.sprite) == "string"
        and module.config.sprite:match("[^/]+$")) or nil
    module.current_sprite_path[idx] = type(module.config.sprite) == "string"
        and resolve_sprite(module.config.sprite) or nil
    module.current_default_scale[idx] = (actor.sprite and actor.sprite.scale)
        or module.config.sprite_scale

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
    -- Apply the current fullscreen state immediately. Visibility is otherwise
    -- only updated when a fullscreen property/focus signal next fires, so an
    -- actor created while a fullscreen client is already up (an Awesome
    -- restart during a video, say) would paint over it until something
    -- happened to change focus.
    update_screen_fullscreen(screen)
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
-- actors on this screen (module.config.sprite), together with the scale that
-- was used -- otherwise recreating the actor (a mode switch, an Awesome
-- restart) would reload the swapped sprite at the config's original
-- sprite_scale and it would jump to a different size.
function module.set_sprite(screen, name)
    local ctrl = module.controllers[screen.index]
    if not ctrl or not ctrl.actor then return end
    local path = resolve_sprite(name)
    -- Probe at scale 1 to learn the native size, then reload at the scale
    -- that matches the current body's largest dimension. Both go through the
    -- sprite cache, so the probe is not a second decode.
    local probe, perr = sprite.load_cached(path, 1)
    if not probe then
        print("[simplephys] sprite swap failed: " .. path
              .. " (" .. tostring(perr) .. ")")
        return
    end
    local target = math.max(ctrl.actor.w, ctrl.actor.h)
    local scale = target / math.max(probe.bw, probe.bh)
    local sp, serr = sprite.load_cached(path, scale)
    if not sp then
        print("[simplephys] sprite swap failed: " .. path
              .. " (" .. tostring(serr) .. ")")
        return
    end
    ctrl.actor:set_sprite(sp)
    module.config.sprite = path
    module.config.sprite_scale = scale
    -- module.config is the __index base of every actor's config, and physics
    -- caches its merged option table per config. Neither key written here is a
    -- physics option, but invalidating after any write to the shared base is
    -- the rule that keeps that cache honest (and it costs one re-merge).
    physics.invalidate_options()
    -- Track the resolved path and the scale this sprite was selected at, so
    -- manual scaling can be reset to the chosen size later.
    module.current_sprite[screen.index] = path:match("[^/]+$") or path
    module.current_sprite_path[screen.index] = path
    module.current_default_scale[screen.index] = scale
    -- Refresh the menu so the marker follows the new sprite.
    if ctrl.actor.get_context_actions then
        ctrl.actor.context_actions = ctrl.actor.get_context_actions()
    else
        ctrl.actor.context_actions = make_actions(screen)
    end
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
-- covers it. (Declared as a local above so set_mode can call it.)
function update_screen_fullscreen(screen)
    if not screen then return end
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

-- A client can move to another screen; re-check every screen, since the
-- screen it left may need to show its actor again (it was hidden behind the
-- client only on that screen).
client.connect_signal("property::screen", function(_)
    for _, ctrl in pairs(module.controllers) do
        if ctrl.screen then
            update_screen_fullscreen(ctrl.screen)
        end
    end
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
-- A screen going away must take its actor with it: dropping only the obstacle
-- cache left the actor's wibox, drive timer and (on a stale screen object)
-- geometry lookups alive forever, which is both a leak and a source of errors
-- from a timer stepping a body whose screen no longer exists.
--
-- s.index is not dependable during removal (the remaining screens are
-- renumbered), so the controller is located by identity first and only then by
-- index.
screen.connect_signal("removed", function(s)
    local idx, ctrl
    for i, c in pairs(module.controllers) do
        if c.screen == s then
            idx, ctrl = i, c
            break
        end
    end
    if not ctrl then
        idx = s and s.index
        ctrl = idx and module.controllers[idx]
    end

    if ctrl then
        if ctrl.actor then
            pcall(function() ctrl.actor:destroy() end)
        end
        if ctrl.box_index then module.boxes[ctrl.box_index] = nil end
        module.controllers[idx] = nil
        module.current_sprite[idx] = nil
    end

    box.drop_obstacles(s)
end)

return module
