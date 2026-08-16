-- simplephys.box
-- Renders the physical body as a floating wibox: a sharp-edged square that
-- rotates around its center. Dragging is grab-side aware: while held, the
-- box hangs from the grabbed point like a damped pendulum (gravity applies,
-- the box swings under the cursor), and releasing hands off the swing
-- velocity as a throw. The physics body is either an OBB (coloured fallback)
-- or the sprite's DOP hull (sprite mode); the wibox surface is
-- large enough to hold it at any angle.

local gears = require("gears")
local wibox = require("wibox")
local awful = require("awful")
local GLib = require("lgi").GLib
local mousegrabber = mousegrabber

local physics = require("simplephys.physics")
local carve = require("simplephys.carve")
local sprite = require("simplephys.sprite")

-- Monotonic wall clock in seconds. os.clock() is CPU time and breaks down
-- whenever the main loop sits idle (it advances far slower than wall time),
-- which made the box crawl and stutter.
local function now()
    return GLib.get_monotonic_time() / 1e6
end

-- Two-argument atan: math.atan2 was removed in Lua 5.4 (math.atan(y, x) took
-- over) while LuaJIT and Lua 5.1-5.2 only have math.atan2. physics.lua already
-- probes for the working form, so reuse its result instead of duplicating the
-- detection (one implementation to audit, and no risk of the two layers
-- disagreeing about which form is available).
local atan2 = physics.atan2

local box = {}
box.__index = box
box.now = now

-- Force a wibox to repaint its shape/mask. These are private AwesomeWM APIs
-- (wibox:_apply_shape, drawable._do_complete_repaint) that may change between
-- versions, so keep every call in one place: a future Awesome update only
-- requires changing this single helper. Each call is additionally pcall'd --
-- if a version drops or renames one of them, the actor degrades to a stale
-- mask instead of throwing on every frame and taking rc.lua down with it.
local function force_wibox_redraw(wb)
    if not wb then return end
    if wb._apply_shape then
        pcall(wb._apply_shape, wb)
    end
    if wb._drawable and wb._drawable._do_complete_repaint then
        pcall(wb._drawable._do_complete_repaint, wb._drawable)
    end
end

-- Load a sprite from config: a string is a PNG path to decode, a table
-- with .paint is a preloaded sprite object. Returns nil (with a warning)
-- when a path cannot be decoded. Goes through the sprite cache, so
-- recreating an actor with the same sprite/scale (mode switch, screen
-- re-add) does not re-decode the PNG or rebuild its hull.
local function load_sprite(path, scale)
    if type(path) == "string" then
        local sp, err = sprite.load_cached(path, scale)
        if sp then
            return sp
        end
        print("[simplephys] sprite load failed: " .. tostring(err))
        return nil
    elseif path and path.paint then
        return path
    end
    return nil
end

function box.new(screen, config)
    local self = setmetatable({}, box)
    self.config = config
    self.screen = screen
    self.spawned = false
    self.grabbing = false
    self.grab_side = nil       -- 'left'|'right'|'top'|'bottom'|'center'
    self.grab_lx, self.grab_ly = 0, 0 -- grab anchor in the box's local frame

    self.size = config.size
    self.tab_len = config.grab_tab_len or 10
    self.tab_out = config.grab_tab_out or 5

    -- Optional sprite: if given, the body's collision extents and the
    -- rendered shape come from the sprite's tight opaque bounding box (so
    -- the physics box matches the sprite's actual pixels), and the coloured
    -- fallback is skipped. A string config.sprite is treated as a PNG path
    -- to load; it may also be a preloaded sprite object. set_sprite can
    -- swap the sprite (hull + paint) at runtime without recreating the box.
    self:set_sprite(load_sprite(config.sprite, config.sprite_scale))

    self.wibox = wibox {
        screen = screen,
        ontop = true,
        visible = true,
        width = self.vis,
        height = self.vis,
        bg = self.sprite and "#00000000" or config.color,
        border_width = config.border_width,
        -- A rectangular (white) border would read exactly like "white
        -- flickering around the sprite" while it moves, so keep it fully
        -- transparent even though border_width is 0.
        border_color = "#00000000",
        cursor = "grabbing",
    }
    -- Tracked so set_geometry only re-sends width/height when the size really
    -- changes (see Fix 4: no resize on every move).
    self._vis = self.vis

    -- The box's face is drawn either as a coloured rectangle or -- when a
    -- sprite is configured -- painted from the sprite's tight bounding box.
    -- A small handle tab sticks out of the grabbed face on the coloured box.
    -- set_shape defines the window's 1-bit mask. For sprites the shape is
    -- painted DIRECTLY from the alpha channel (sprites can have transparent
    -- holes inside their bounding box), so the mask follows the exact
    -- silhouette -- no black pseudo-transparency background bleeds around
    -- or inside the figure. For the coloured fallback the mask is the
    -- rotated face (+ grab tab), filled by Awesome itself.
    -- hw/hh are read from `self` (not captured) so a sprite swap resizes
    -- the mask correctly.
    self.wibox:set_shape(function(cr, w, h)
        cr:translate(w / 2, h / 2)
        if self.sprite then
            -- No separate CLEAR pass: sprite.paint() uses the SOURCE operator
            -- with EXTEND_NONE, so it replaces every pixel (transparent
            -- texels and everything outside the sprite included) in a single
            -- pass. The old mask is overwritten, not blended over, so there
            -- is no white edge flash and no "inverse ghosting".
            cr:rotate(self.phys.angle)
            self.sprite.paint(cr)
        else
            -- Coloured fallback: the mask is re-derived from this path on
            -- every call, so no stale pixels linger.
            local hw, hh = self.hw, self.hh
            cr:rotate(self.phys.angle)
            cr:rectangle(-hw, -hh, self.w, self.h)
            cr:close_path()

            local side = self.grab_side
            if side and side ~= "center" then
                local t = self.tab_len / 2
                local o = self.tab_out
                if side == "right" then
                    cr:rectangle(hw, self.grab_ly - t, o, 2 * t)
                elseif side == "left" then
                    cr:rectangle(-hw - o, self.grab_ly - t, o, 2 * t)
                elseif side == "top" then
                    cr:rectangle(self.grab_lx - t, -hh - o, 2 * t, o)
                else -- bottom
                    cr:rectangle(self.grab_lx - t, hh, 2 * t, o)
                end
            end
        end
    end)

    -- For sprites: paint the rotated texture every redraw via the drawable's
    -- background_image hook (painted after the bg, before widgets). The clip
    -- here is the spine's tight bounding box -- the mask itself is painted
    -- by set_shape above from the alpha channel.
    if self.sprite then
        self:set_bgimage(self.sprite)
    end

    self.wibox:buttons(gears.table.join(
        awful.button({}, 1, function() self:grab() end),
        awful.button({}, 3, function() self:show_menu() end)
    ))

    self.get_context_actions = config.get_context_actions
    self.context_actions = config.context_actions
    self.spawned = false

    return self
end

-- Swap the actor's sprite (collision hull + paint) at runtime. The body
-- keeps its position, angle and velocities; only the shape changes. The
-- sprite object must already be loaded at the desired scale (callers pick
-- the scale so the on-screen size stays comparable). Accepts nil to fall
-- back to the coloured box.
function box:set_sprite(sp)
    local cx = self.phys and self.phys.cx or 0
    local cy = self.phys and self.phys.cy or 0
    local vx, vy, angle, omega = 0, 0, 0, 0
    if self.phys then
        vx, vy = self.phys.vx, self.phys.vy
        angle, omega = self.phys.angle, self.phys.omega
    end

    self.sprite = sp
    if sp then
        self.w, self.h = sp.bw, sp.bh
        -- The sprite hull is centred on its centre of mass (see sprite.lua),
        -- so the body pivot IS the COM and the sprite's bbox centre sits at
        -- (-com_x, -com_y) in the body frame. Rendering compensates for the
        -- offset, and grabbing adds it back when classifying faces against
        -- the sprite's visible bbox.
        self.com_x, self.com_y = sp.com_x or 0, sp.com_y or 0
    else
        self.w, self.h = self.config.size, self.config.size
        self.com_x, self.com_y = 0, 0
    end
    self.hw = self.w / 2
    self.hh = self.h / 2
    self.size = math.max(self.w, self.h)

    -- Surface must fit the box's diagonal at 45 deg plus the grab handle tab.
    -- A COM-centred sprite additionally ORBITS its bbox centre around the
    -- pivot at radius |com| while spinning, so that reach is added too.
    local com_r = math.sqrt(self.com_x * self.com_x + self.com_y * self.com_y)
    self.vis = math.ceil(self.size * math.sqrt(2) + 2 * com_r)
             + 2 * self.config.border_width
             + 2 * self.tab_out

    -- Sprite bodies collide as their DOP hull (the tight convex polygon of
    -- the sprite's opaque pixels): SAT projects its own edge normals, so
    -- the collision footprint follows the figure, not a rotated box.
    -- Polygon hulls have arbitrary edge directions, so they don't round
    -- to 90-deg axes the way boxes do: keep the resting angle as-is
    -- (no_snap) so the hull rests naturally on its own edges.
    if sp and sp.poly then
        local v = {}
        for i, p in ipairs(sp.poly) do
            v[(i - 1) * 2 + 1] = p.x
            v[(i - 1) * 2 + 2] = p.y
        end
        self.phys = physics.new_poly(cx, cy, v)
        self.config.no_snap = true
    else
        self.phys = physics.new_box(cx, cy, self.w, self.h)
        -- Swapping a polygon hull back to a plain OBB must also drop the
        -- no_snap override this function set, or the box would keep the
        -- polygon's "rest at any angle" behaviour. Use an explicit false
        -- (not nil) so the box truly snaps to its stable axis-aligned pose
        -- instead of silently inheriting the global no_snap default.
        self.config.no_snap = false
    end
    -- physics caches the merged option table on the config; the two writes
    -- above happen AFTER the actor has been stepping, so without an explicit
    -- invalidation the simulation would keep using the previous no_snap.
    physics.invalidate_options(self.config)
    self.phys.vx, self.phys.vy = vx, vy
    self.phys.angle, self.phys.omega = angle, omega
    -- The body was reshaped: the previous frame's settling contact no longer
    -- describes this hull.
    physics.wake(self.phys)

    if self.wibox then
        -- The set_shape closure reads self.sprite / self.phys dynamically
        -- and picks the new sprite up on the next paint; the bgimage
        -- closure captured the old sprite, so it is re-installed below.
        -- Resize the surface (it must fit the new sprite's diagonal) and
        -- repaint immediately.
        self.wibox:geometry { width = self.vis, height = self.vis }
        self._vis = self.vis
        self.wibox.bg = sp and "#00000000" or self.config.color
        self:set_bgimage(sp)
        self._last_angle = nil
        -- The new hull may overlap an obstacle at the current pose; ease it
        -- free like a fresh spawn, then publish the corrected position --
        -- unclip moves the body, so rendering before it would show the old
        -- (clipped) pose until the next frame.
        physics.unclip(self.phys, self:obstacles(), self.config)
        self:set_geometry()
    end
end

-- Paint the sprite texture as the wibox's background image. The closure
-- captures the sprite object, so it must be re-installed on every swap.
-- Passing nil clears the background image instead of installing a callback:
-- the callback dereferences sprite.bw / sprite.paint, so a nil sprite would
-- turn every repaint into an error (set_sprite(nil) is the coloured-box
-- fallback path, e.g. when a PNG fails to decode at runtime).
function box:set_bgimage(sp)
    if not self.wibox then return end
    if not sp then
        self.wibox:set_bgimage(nil)
        return
    end
    self.wibox:set_bgimage(function(context, cr, w, h, sprite, ref)
        cr:save()
        cr:translate(w / 2, h / 2)
        cr:rotate(ref.phys.angle)
        -- No CLEAR and no exact bbox clip. sprite.paint() uses SOURCE +
        -- EXTEND_NONE, so it replaces the whole wibox surface in one pass and
        -- transparent / edge texels cannot expose the square wibox background.
        -- The previous exact clip was a fraction of a pixel too small after
        -- rotation + subpixel rounding, which produced a white edge seam.
        sprite.paint(cr)
        cr:restore()
    end, sp, self)
end

function box:workarea()
    return self.screen.workarea
end

function box:set_geometry()
    -- destroy() drops the wibox; a queued timer tick must not resurrect it.
    if not self.wibox then return end
    local half = self.vis / 2
    local x = math.floor(self.phys.cx - half + 0.5)
    local y = math.floor(self.phys.cy - half + 0.5)
    -- Move only when the position actually changed. Resending width/height on
    -- every frame (even unchanged) triggers extra resize/expose handling that
    -- can flash the square wibox around the sprite, so the size is only
    -- re-sent when it genuinely changes (sprite swap / resize).
    local moved = x ~= (self._gx or math.huge) or y ~= (self._gy or math.huge)
    if moved then
        self._gx, self._gy = x, y
        self.wibox:geometry { x = x, y = y }
    end
    if self._vis ~= self.vis then
        self._vis = self.vis
        self.wibox:geometry { width = self.vis, height = self.vis }
        self._last_angle = nil
    end
    local changed = math.abs(self.phys.angle - (self._last_angle or math.huge)) >= 0.01
    if changed then
        force_wibox_redraw(self.wibox)
        self._last_angle = self.phys.angle
    end
end

-- Drop the box at the centre of the screen, at rest.
function box:respawn()
    local a = self:workarea()
    self.phys.cx = a.x + a.width / 2
    self.phys.cy = a.y + a.height / 2
    self.phys.vx = 0
    self.phys.vy = 20
    self.phys.angle = 0
    self.phys.omega = 0
    self.grab_side = nil
    -- Teleported: drop any settling state from the old position.
    physics.wake(self.phys)
    -- On AwesomeWM restart the wiboxes are destroyed and recreated, so a fresh
    -- box is planted at the workarea centre -- which may happen to overlap a
    -- floating client or sit flush under the wibar. Push it free along the
    -- shallowest separating axis before the first frame renders, so it never
    -- appears stuck inside a window; physics.step's resolve handles ongoing
    -- collisions from there.
    physics.unclip(self.phys, self:obstacles(), self.config)
    self:set_geometry()
end

-- Reset position (exposed to the context menu).
function box:reset_position()
    self:respawn()
end

-- Stop the drive timer and tear the actor down. Used when switching modes and
-- when a screen goes away.
-- (awesome 4.3's gears.timer has no finish(); stop() is the port.)
--
-- AwesomeWM 4.3 has no public wibox destructor: a wibox disappears when it is
-- hidden AND nothing references it any more. The set_shape and bgimage
-- callbacks installed by this actor capture `self` (and the sprite surface),
-- so they are cleared explicitly -- otherwise every mode switch would leave a
-- retained closure graph holding a cairo surface alive for the rest of the
-- session.
function box:destroy()
    self:close_menu()
    -- Stop an active mousegrabber: a grab in progress while switching modes
    -- or tearing down would otherwise keep running on a dead actor.
    if self.grabbing then
        pcall(mousegrabber.stop)
        self.grabbing = false
        self.grab_side = nil
    end
    if self.timer then
        self.timer:stop()
        self.timer = nil
    end
    if self.wibox then
        local wb = self.wibox
        wb.visible = false
        -- Drop the callbacks that capture this actor and its sprite.
        pcall(function() wb:set_bgimage(nil) end)
        pcall(function() wb:set_shape(nil) end)
        pcall(function() wb:buttons({}) end)
        self.wibox = nil
    end
    self.sprite = nil
    self.spawned = false
end

-- Show or hide the box's wiboxes (and any open menu).
-- Used by the fullscreen tracker: when a fullscreen window covers the screen,
-- the physics actor is hidden so it doesn't paint over the fullscreen client.
function box:set_visible(visible)
    if self.wibox then self.wibox.visible = visible end
    -- Hiding CLOSES the menu instead of merely hiding it: a menu that is only
    -- made invisible stays alive, so when the actor becomes visible again (the
    -- fullscreen client closed, possibly minutes later) a stale menu would pop
    -- back onto the screen at its old position. Closing also releases its
    -- key grabber.
    if not visible then
        self:close_menu()
    end
    -- A hidden actor must not keep following the mouse invisibly; release any
    -- active grab so the body stops tracking the cursor.
    if not visible and self.grabbing then
        pcall(mousegrabber.stop)
        self.grabbing = false
        self.grab_side = nil
        self.grab_lx, self.grab_ly = 0, 0
        self.phys.vx, self.phys.vy, self.phys.omega = 0, 0, 0
        physics.wake(self.phys)
    end
end

-- Right-click context menu. Replaces awful.menu: a tiny wibox with clickable
-- rows. No mousegrabber is involved, so the menu can never trap or block mouse
-- input (awful.menu runs an internal grabber to catch outside clicks, which
-- fights our grab() grabber and freezes the pointer).
--
-- The row count is data-driven (one entry per PNG in the sprite dir), so the
-- menu must not assume it fits: rows are laid out in COLUMNS capped to the
-- workarea height. Without that, a sprite folder with a few dozen files
-- produced a menu taller than the screen whose lower half was unreachable
-- (and a negative y from the placement clamp).
-- Esc or re-clicking the box closes it.
function box:show_menu()
    if self._menu then
        self:close_menu()
        return
    end
    -- A submenu (e.g. the sprite / scale pickers) may have stashed a one-shot
    -- item list to show instead of the normal context actions.
    local items
    if self._menu_items_override then
        items = self._menu_items_override
        self._menu_items_override = nil
    else
        -- Rebuild the actions on open so the menu always reflects the current
        -- sprite directory and the current-sprite marker (e.g. after a swap or
        -- a directory change), without coupling box.lua to init.lua.
        if self.get_context_actions then
            self.context_actions = self.get_context_actions()
        end
        items = self.context_actions
    end
    if not items then
        self:respawn()
        return
    end

    local coords = mouse.coords()
    local wa = self.screen.workarea
    local row_h = self.config.menu_row_h or 26
    local pad = 5
    local col_w = self.config.menu_width or 190

    -- How many rows fit in the workarea, and how many columns that needs.
    local max_rows = math.floor((wa.height - 2 * pad) / row_h)
    if max_rows < 1 then max_rows = 1 end
    local rows_per_col = math.min(#items, max_rows)
    local ncols = math.ceil(#items / rows_per_col)
    -- Never grow wider than the workarea either; if even that is not enough,
    -- the remaining entries are dropped rather than drawn off-screen.
    local max_cols = math.max(1, math.floor(wa.width / col_w))
    if ncols > max_cols then ncols = max_cols end

    local width = ncols * col_w
    local height = rows_per_col * row_h + 2 * pad

    local m = wibox {
        screen = self.screen,
        ontop = true,
        visible = true,
        x = math.max(wa.x, math.min(coords.x + 4, wa.x + wa.width - width)),
        y = math.max(wa.y, math.min(coords.y + 4, wa.y + wa.height - height)),
        width = width,
        height = height,
        bg = "#262626f2",
        border_width = 1,
        border_color = "#6b6b6b",
    }
    self._menu = m

    local columns = wibox.layout.fixed.horizontal()
    local col, in_col = nil, 0
    local shown = math.min(#items, ncols * rows_per_col)
    for i = 1, shown do
        local item = items[i]
        if in_col == 0 then
            col = wibox.layout.fixed.vertical()
            columns:add(wibox.container.constraint(col, "exact", col_w))
        end
        local row = wibox.container.background(wibox.widget.textbox(item[1]))
        row:set_fg("#eeeeee")
        row:connect_signal("mouse::enter", function() row:set_bg("#3d6ea5") end)
        row:connect_signal("mouse::leave", function() row:set_bg("#00000000") end)
        row:buttons(gears.table.join(
            awful.button({}, 1, function()
                self:close_menu()
                item[2]()
            end),
            awful.button({}, 3, function() self:close_menu() end)
        ))
        col:add(wibox.container.margin(row, 10, 10, 4, 4))
        in_col = in_col + 1
        if in_col >= rows_per_col then in_col = 0 end
    end
    -- Right-clicking the menu background also closes it.
    m:buttons(gears.table.join(awful.button({}, 3, function() self:close_menu() end)))
    m:set_widget(columns)

    -- Escape closes the menu. The comment above promised this behaviour but
    -- nothing implemented it, so the only way out was clicking. The grabber is
    -- always torn down by close_menu (which every exit path calls, including
    -- destroy() and set_visible(false)), so the keyboard cannot stay captured
    -- with no menu on screen.
    --
    -- The keyboard grab is DEFERRED until show_menu returns. Grabbing the
    -- keyboard from inside a button callback deadlocks the pointer in
    -- AwesomeWM: the press activates the wibox's synchronous passive pointer
    -- grab, and the keygrabber's xcb_grab_keyboard issued while that grab is
    -- still frozen makes the later allow_events unable to release the pointer.
    -- The mouse then stays frozen -- dead cursor, dead menu -- until the wibox
    -- (and its grab) is destroyed. Running the grab on the next main-loop
    -- iteration gets it out of the event handler, after the pointer grab has
    -- been allowed. The grab is only taken if the menu is still open, and
    -- close_menu clears self._menu_grabber, so a menu closed before the
    -- deferred call runs cannot leave the keyboard captured.
    GLib.idle_add(GLib.PRIORITY_DEFAULT, function()
        if self._menu ~= m then
            return false
        end
        local ok, grabber = pcall(awful.keygrabber.run, function(_, key, event)
            if event == "press" and (key == "Escape" or key == "q") then
                self:close_menu()
            end
        end)
        if ok then
            self._menu_grabber = grabber
        end
        return false
    end)
end

-- Open a one-shot submenu: show `items` in place of the normal context
-- actions. Used by the sprite / scale drill-down menus in init.lua.
function box:show_submenu(items)
    self:close_menu()
    self._menu_items_override = items
    self:show_menu()
end

function box:close_menu()
    if self._menu_grabber then
        pcall(awful.keygrabber.stop, self._menu_grabber)
        self._menu_grabber = nil
    end
    if self._menu then
        self._menu.visible = false
        self._menu = nil
    end
end

-- Per-screen obstacle cache. The heavy scan (client.get + geometry per
-- client) only runs when a relevant property changes (signals wired in
-- init.lua call box.invalidate_obstacles) or at most every obstacle_cache_ttl
-- seconds as a safety net for unmodeled changes (workarea, stacking). Static
-- windows -- the common case -- hit the cache every frame, so we avoid
-- scanning all clients 120× per second per actor.
local obstacle_state = {}

function box.invalidate_obstacles(screen)
    local st = obstacle_state[screen and screen.index]
    if st then st.dirty = true end
end

function box.drop_obstacles(screen)
    if screen then obstacle_state[screen.index] = nil end
end

function box:obstacles()
    local idx = self.screen.index
    local st = obstacle_state[idx]
    if not st then
        st = { dirty = true, list = {}, track = {}, occ = {}, seen = {},
               pieces = {}, last_build = 0 }
        obstacle_state[idx] = st
    end
    local t = now()
    -- Rebuild on a dirty flag (set by client/screen signals) or, as a safety
    -- net for changes we don't get an explicit signal for, periodically.
    local ttl = self.config.obstacle_cache_ttl or 0.5
    if st.dirty or (t - st.last_build) > ttl then
        st.list = box._build_obstacles(self.screen, st, self.config)
        st.dirty = false
        st.last_build = t
    end
    return st.list
end

-- Build the obstacle list for `screen` (called only on cache miss). The screen
-- edges act as thick walls (config.wall_thickness, 8px by default: a typical
-- fling moves the box only a few px per sub-step, so 8px holds; a box that
-- escapes is caught by the off-screen recovery in step()). Each visible
-- FLOATING window becomes one or more collision obstacles carrying its
-- per-second velocity (tracked across rebuilds). Parts of a floating window
-- that are VISUALLY OBSCURED by a fixed (non-floating) window stacked above it
-- are not collidable: client.get(s, true) returns clients in stacking order
-- from TOP to BOTTOM (AwesomeWM 4.3 documents this on the `stacked` argument
-- of awful.client.visible/tiled/next, which forward it verbatim), so the fixed
-- windows already walked are exactly the occluders above the floating window
-- about to be emitted; each float is carved (axis-aligned rectangle
-- subtraction) into its visible pieces only. If a future Awesome ever reversed
-- that order the carve would mask against the wrong set, so the assumption is
-- called out here explicitly.
--
-- The obstacle tables are POOLED in st.list: a rebuild overwrites the existing
-- entries in place and only allocates when the count grows. Rebuilds are rare
-- now (signal-driven), but they used to allocate a fresh table per wall, per
-- window and per carve piece every time.
function box._build_obstacles(screen, st, config)
    local a = screen.workarea
    local w = (config and config.wall_thickness) or 8
    local list = st.list or {}
    st.list = list

    local n = 0
    local function emit(x, y, ow, oh, vx, vy)
        n = n + 1
        local o = list[n]
        if not o then o = {}; list[n] = o end
        o.x, o.y, o.w, o.h, o.vx, o.vy = x, y, ow, oh, vx, vy
        return o
    end

    emit(a.x - w, a.y, w, a.height, 0, 0)             -- left
    emit(a.x + a.width, a.y, w, a.height, 0, 0)       -- right
    emit(a.x, a.y - w, a.width, w, 0, 0)              -- ceiling
    emit(a.x, a.y + a.height, a.width, w, 0, 0)       -- floor

    local track, occ, seen = st.track, st.occ, st.seen
    for k in pairs(seen) do seen[k] = nil end

    -- Scratch rect reused for the window being carved (carve.subtract never
    -- retains or mutates its input).
    st.win = st.win or {}
    local win = st.win

    local t = now()
    local clients = client.get(screen, true)
    local oc = 0

    for _, c in ipairs(clients) do
        seen[c] = true
        if not c:isvisible() or c.minimized or c.hidden then
            -- Not on screen: neither a collider nor an occluder.
        elseif c.floating and not c.fullscreen and not c.maximized then
            local g = c:geometry()
            if g then
                -- Reuse the tracked entry (no per-rebuild table allocation).
                local prev = track[c]
                if not prev then prev = {}; track[c] = prev end
                local vx, vy = 0, 0
                if prev.t then
                    local d = t - prev.t
                    if d > 1e-4 then
                        vx = (g.x - prev.x) / d
                        vy = (g.y - prev.y) / d
                    end
                end
                prev.x, prev.y, prev.t = g.x, g.y, t

                -- Normalize geometry() ({x,y,width,height}) to the obstacle
                -- keys ({x,y,w,h}) used by the physics layer and the carver.
                win.x, win.y, win.w, win.h = g.x, g.y, g.width, g.height

                if oc > 0 then
                    -- Only the unobscured pieces collide.
                    local pieces = carve.subtract(win, occ, oc, nil, st.pieces)
                    for i = 1, #pieces do
                        local p = pieces[i]
                        emit(p.x, p.y, p.w, p.h, vx, vy)
                    end
                else
                    emit(win.x, win.y, win.w, win.h, vx, vy)
                end
            end
        else
            -- Fixed windows are never colliders, only occluders for floats
            -- stacked above them. Skip desktop/dock gadgets (icons/widgets)
            -- so they don't hide the box. The occluder is padded by the
            -- window's own border_width: c:geometry() excludes the border,
            -- but the visible window edge extends exactly that far past the
            -- reported rect, so that is the size of the real edge seam to
            -- close. Windows without a border (border_width nil/0) are not
            -- padded, leaving genuinely visible gaps open.
            local typ = c.type
            if typ ~= "desktop" and typ ~= "dock" then
                local g = c:geometry()
                if g then
                    oc = oc + 1
                    local o = occ[oc]
                    if not o then o = {}; occ[oc] = o end
                    local pad = c.border_width or 0
                    o.x, o.y, o.w, o.h = g.x - pad, g.y - pad,
                                         g.width + 2 * pad, g.height + 2 * pad
                end
            end
        end
    end
    for i = oc + 1, #occ do occ[i] = nil end
    -- Trim pooled entries beyond the current count: #list is what the physics
    -- loop iterates, so leftovers from a rebuild with more windows must go.
    for i = #list, n + 1, -1 do list[i] = nil end
    -- Drop velocity-tracking entries for clients no longer present so the
    -- table cannot grow without bound across restarts / client closures.
    for c in pairs(track) do
        if not seen[c] then track[c] = nil end
    end
    return list
end

function box:step(dt)
    if self.grabbing then
        self:grab_step(dt)
        return
    end
    physics.step(self.phys, dt, self:obstacles(), self.config)

    -- Recovery: if the box ever ends up off-screen anyway (last resort, the
    -- thick walls and the grab clamp should make this unreachable), pull it
    -- back in and stop it instead of flying away forever.
    local a = self:workarea()
    local m = self.vis / 2 + 8
    local cx, cy = self.phys.cx, self.phys.cy
    if cx < a.x - m or cx > a.x + a.width + m
    or cy < a.y - m or cy > a.y + a.height + m then
        local half = self.vis / 2
        self.phys.cx = math.max(a.x + half, math.min(cx, a.x + a.width - half))
        self.phys.cy = math.max(a.y + half, math.min(cy, a.y + a.height - half))
        self.phys.vx, self.phys.vy, self.phys.omega = 0, 0, 0
    end

    self:set_geometry()
end

-- Advance the box while it is held. Center grabs pin the box to the cursor
-- (no rotation). Face grabs turn it into a damped pendulum swinging from the
-- grabbed anchor point: gravity accelerates the box around the pivot, so it
-- hangs and swings under the cursor instead of being glued to it. The swing
-- velocity (pend_w) is kept separately from the body and handed to physics
-- as the release spin.
function box:grab_step(dt)
    dt = math.min(dt, 0.1)
    local px, py = self.grab_mx, self.grab_my

    if self.grab_side == "center" then
        -- Pin the grabbed local point to the cursor. With a COM-centred
        -- pivot the bbox centre is not the pivot, so gluing the pivot to
        -- the cursor (the old behaviour) would make a sprite with an
        -- asymmetric silhouette visibly drift off the pointer; keeping the
        -- grab point glued holds the figure exactly where it was caught.
        local cos_a, sin_a = math.cos(self.phys.angle), math.sin(self.phys.angle)
        self.phys.cx = px - (self.grab_lx * cos_a - self.grab_ly * sin_a)
        self.phys.cy = py - (self.grab_lx * sin_a + self.grab_ly * cos_a)
    else
        -- Pendulum: rod from the pivot (cursor) to the body's COM, length
        -- = distance from the COM to the grabbed anchor point. phi is
        -- the rod angle, pi/2 is straight down. Tipping it by 180deg keeps
        -- the anchor glued to the pivot as the box rotates.
        local d = self.grab_dist
        local phi = atan2(self.phys.cy - py, self.phys.cx - px)
        local w = self.pend_w
        w = (w + (-self.config.gravity / d * math.sin(phi - math.pi / 2)) * dt)
           * math.exp(-self.config.pend_damping * dt)
        phi = phi + w * dt
        self.pend_w = w

        self.phys.cx = px + d * math.cos(phi)
        self.phys.cy = py + d * math.sin(phi)
        self.phys.angle = atan2(-math.sin(phi), -math.cos(phi))
                        - atan2(self.grab_ly, self.grab_lx)
        self.phys.omega = 0 -- spin is owned by pend_w while held
    end

    -- Never let the box leave the screen while held (a pendulum hung under
    -- a cursor dragged off-edge must not release the box off-screen).
    local a = self:workarea()
    local half = self.vis / 2
    self.phys.cx = math.max(a.x + half, math.min(self.phys.cx, a.x + a.width - half))
    self.phys.cy = math.max(a.y + half, math.min(self.phys.cy, a.y + a.height - half))

    self.phys.vx, self.phys.vy = 0, 0
    self:record_sample()
    self:set_geometry()
end

-- Keep a rolling window of the cursor (pivot) position while the box is
-- held, used at release to derive the pivot's own velocity so a fling keeps
-- its momentum.
function box:record_sample()
    local s = self.pivot_samples
    local last = s[#s]
    local moved = not last
        or math.abs(self.grab_mx - last.x) > 0.5
        or math.abs(self.grab_my - last.y) > 0.5
    if moved then
        s[#s + 1] = { t = now(), x = self.grab_mx, y = self.grab_my }
        if #s > 12 then table.remove(s, 1) end
    end
end

-- Decide which face (or the center) is grabbed, given the cursor position
-- in the box's BBOX-CENTRE local frame (for sprite bodies the physics pivot
-- is the hull's COM, so grab() shifts the cursor into this frame before
-- calling; the anchors returned here are mapped back into the COM frame).
-- Returns the side and the anchor point (the point on that face that stays
-- glued to the cursor while dragging).
function box:classify_grab(lx, ly)
    local hw, hh = self.hw, self.hh
    local clampx = function(v) return math.max(-hw, math.min(v, hw)) end
    local clampy = function(v) return math.max(-hh, math.min(v, hh)) end
    local inner = math.min(hw, hh)

    -- Grabs inside this fraction of the body's inner radius pin the body to the
    -- cursor instead of hanging it as a pendulum.
    local cr = self.config.grab_center_ratio or 0.15
    if lx * lx + ly * ly <= (cr * inner) * (cr * inner) then
        return "center", lx, ly
    end

    local dl = lx + hw  -- positive when the cursor pokes past the left face
    local dr = hw - lx
    local dt = ly + hh
    local db = hh - ly
    local min = math.min(dl, dr, dt, db)

    if min == dl then
        return "left", -hw, clampy(ly)
    elseif min == dr then
        return "right", hw, clampy(ly)
    elseif min == dt then
        return "top", clampx(lx), -hh
    else
        return "bottom", clampx(lx), hh
    end
end

-- Grab the box with mousegrabber (core input module, v4.3 API: a cursor
-- name string, callback receives a status table with x, y, buttons[1..5]).
-- The grabbed side is classified up front; the grabber callback only tracks
-- the cursor and watches for release, while box:grab_step (driven by the
-- step timer) advances the box as a pendulum hanging from the cursor.
-- Releasing hands the pendulum state over to the physics (see
-- box:release_toss) so the motion stays continuous.
function box:grab()
    if self.grabbing then return end
    self:close_menu()

    local coords = mouse.coords()
    local dx = coords.x - self.phys.cx
    local dy = coords.y - self.phys.cy
    local cos_a, sin_a = math.cos(self.phys.angle), math.sin(self.phys.angle)
    -- Cursor position in the box's rotating local frame. The pivot is the
    -- hull's centre of mass, but the grab faces/anchors are defined on the
    -- sprite's visible bounding box (whose centre sits at (-com_x, -com_y)
    -- in the COM frame), so classify in the bbox frame and map the anchor
    -- back into the COM frame the pendulum actually swings about.
    local lx = cos_a * dx + sin_a * dy
    local ly = -sin_a * dx + cos_a * dy
    local ox, oy = self.com_x or 0, self.com_y or 0

    local side, alx, aly = self:classify_grab(lx + ox, ly + oy)
    self.grab_side = side
    self.grab_lx = alx - ox
    self.grab_ly = aly - oy
    self.grab_dist = math.sqrt(self.grab_lx * self.grab_lx
                             + self.grab_ly * self.grab_ly)
    -- The pendulum in grab_step divides gravity by the rod length, so a
    -- near-zero rod would produce an absurd angular acceleration (or a
    -- division by zero). classify_grab already routes true centre grabs to
    -- the "center" mode, but a very small body can hand back a face anchor
    -- only a pixel or two from the pivot; treat that as a centre grab and
    -- floor the length as a second line of defence.
    if self.grab_side ~= "center" and self.grab_dist < 2 then
        self.grab_side = "center"
    end
    self.grab_dist = math.max(self.grab_dist, 1e-3)
    self.grab_mx, self.grab_my = coords.x, coords.y
    self.pend_w = 0
    self.pivot_samples = {}
    self.phys.vx, self.phys.vy = 0, 0
    self.phys.omega = 0
    -- The body is now driven by the cursor, not by contacts: any settling
    -- state from the previous frame is stale.
    physics.wake(self.phys)
    self.grabbing = true

    local ok = pcall(mousegrabber.run, function(m)
        self.grab_mx, self.grab_my = m.x, m.y
        if not m.buttons[1] then
            self:release_toss()
            self.grabbing = false
            self.grab_side = nil
            return false
        end
        return true
    end, "fleur")

    -- If the grab could not start (e.g. another grabber is active), release
    -- the flag so the box stays grabbable on the next click.
    if not ok then
        self.grabbing = false
        self.grab_side = nil
    else
        -- Grab state (side / tab) changed without the angle moving, so force a
        -- repaint so the grab handle appears immediately.
        self._last_angle = nil
        self:set_geometry()
    end
end

-- Release the box. Face grabs hand the pendulum right over to the physics:
-- the bob's swing velocity (analytic, from the pendulum state) plus the
-- cursor's own velocity become the throw, and the swing rate becomes the
-- spin, so the held and free simulations stay one continuous motion (no
-- dead drop after a swing). Center grabs just inherit the cursor velocity.
function box:release_toss()
    local spin = self.pend_w
    self.pend_w = 0

    -- Cursor (pivot) velocity over the throw window.
    local s = self.pivot_samples
    self.pivot_samples = {}
    local pvx, pvy = 0, 0
    if #s >= 2 then
        local last = s[#s]
        local first = 1
        while first < #s and last.t - s[first].t > self.config.throw_window do
            first = first + 1
        end
        local dt = last.t - s[first].t
        if dt >= 0.01 then
            pvx = (last.x - s[first].x) / dt
            pvy = (last.y - s[first].y) / dt
        end
    end

    if self.grab_side ~= "center" then
        -- Bob velocity = swing about the pivot + pivot motion.
        local phi = atan2(self.phys.cy - self.grab_my, self.phys.cx - self.grab_mx)
        self.phys.omega = spin * self.config.toss_spin
        self.phys.vx = (-spin * self.grab_dist * math.sin(phi) + pvx)
            * self.config.throw_multiplier
        self.phys.vy = (spin * self.grab_dist * math.cos(phi) + pvy)
            * self.config.throw_multiplier
    else
        self.phys.vx = pvx * self.config.throw_multiplier
        self.phys.vy = pvy * self.config.throw_multiplier
    end

    -- The body is handed back to the integrator: its settling state predates
    -- the grab and must not gate the first sub-step of the throw.
    physics.wake(self.phys)

    -- If the body was dragged into geometry while held (it never collides
    -- during a grab), ease it free on release so it doesn't pop violently.
    -- keep_velocity: the default ejection OVERWRITES vx/vy with a fixed shove,
    -- which would silently discard the throw the user just performed whenever
    -- the release happened to overlap a window. Instead, keep the throw and
    -- only cancel the component driving into the surface, plus a small
    -- separating nudge so the body actually leaves the seam.
    local freed, nx, ny = physics.unclip(self.phys, self:obstacles(),
                                         self.config, nil, true)
    if freed > 0 then
        local vn = self.phys.vx * nx + self.phys.vy * ny
        if vn < 0 then
            local push = physics.merge_options(self.config).unclip_push * 0.5
            self.phys.vx = self.phys.vx - vn * nx + nx * push
            self.phys.vy = self.phys.vy - vn * ny + ny * push
        end
    end
end

return box