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

-- math.atan2 was removed in Lua 5.4 (math.atan(y, x) took over); LuaJIT and
-- Lua 5.1-5.2 still want the two-argument form, so support both.
local atan2
if math.atan2 then
    atan2 = math.atan2
else
    atan2 = function(y, x)
        if x > 0 then
            return math.atan(y / x)
        elseif x < 0 then
            return math.atan(y / x) + math.pi * (y >= 0 and 1 or -1)
        elseif y > 0 then
            return math.pi / 2
        elseif y < 0 then
            return -math.pi / 2
        end
        return 0
    end
end

local box = {}
box.__index = box
box.now = now

-- Force a wibox to repaint its shape/mask. These are private AwesomeWM APIs
-- that may change between versions, so keep every call in one place; a future
-- Awesome update only requires changing this single helper.
local function force_wibox_redraw(wb)
    if not wb then return end
    if wb._apply_shape then wb:_apply_shape() end
    if wb._drawable and wb._drawable._do_complete_repaint then
        wb._drawable:_do_complete_repaint()
    end
end

-- Load a sprite from config: a string is a PNG path to decode, a table
-- with .paint is a preloaded sprite object. Returns nil (with a warning)
-- when a path cannot be decoded.
local function load_sprite(path, scale)
    if type(path) == "string" then
        local sp, err = sprite.load(path, scale)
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
        border_color = config.border_color,
        cursor = "grabbing",
    }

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
            -- Reuse the texture paint: translate+rotate+NEAREST blit. On the
            -- A1 mask surface, painting the sprite's alpha writes the exact
            -- silhouette (holes included) and leaves no path behind, so the
            -- later fill() is a no-op.
            cr:rotate(self.phys.angle)
            self.sprite.paint(cr)
        else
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
    else
        self.w, self.h = self.config.size, self.config.size
    end
    self.hw = self.w / 2
    self.hh = self.h / 2
    self.size = math.max(self.w, self.h)

    -- Surface must fit the box's diagonal at 45 deg plus the grab handle tab.
    self.vis = math.ceil(self.size * math.sqrt(2))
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
    end
    self.phys.vx, self.phys.vy = vx, vy
    self.phys.angle, self.phys.omega = angle, omega

    if self.wibox then
        -- The set_shape closure reads self.sprite / self.phys dynamically
        -- and picks the new sprite up on the next paint; the bgimage
        -- closure captured the old sprite, so it is re-installed below.
        -- Resize the surface (it must fit the new sprite's diagonal) and
        -- repaint immediately.
        self.wibox:geometry { width = self.vis, height = self.vis }
        self:set_bgimage(sp)
        self._last_angle = nil
        self:set_geometry()
        -- The new hull may overlap an obstacle at the current pose; ease it
        -- free like a fresh spawn.
        physics.unclip(self.phys, self:obstacles(), self.config)
    end
end

-- Paint the sprite texture as the wibox's background image. The closure
-- captures the sprite object, so it must be re-installed on every swap.
function box:set_bgimage(sp)
    self.wibox:set_bgimage(function(context, cr, w, h, sprite, ref)
        cr:save()
        cr:translate(w / 2, h / 2)
        cr:rotate(ref.phys.angle)
        cr:rectangle(-sprite.bw / 2, -sprite.bh / 2, sprite.bw, sprite.bh)
        cr:clip()
        sprite.paint(cr)
        cr:restore()
    end, sp, self)
end

function box:workarea()
    return self.screen.workarea
end

function box:set_geometry()
    local half = self.vis / 2
    local x = math.floor(self.phys.cx - half + 0.5)
    local y = math.floor(self.phys.cy - half + 0.5)
    -- Only touch the X server when something actually changed: geometry on
    -- movement, shape+repaint on rotation. Thirteen windows re-applied and
    -- re-rendered every frame starve the physics timer on loaded machines.
    local moved = x ~= (self._gx or math.huge) or y ~= (self._gy or math.huge)
    if moved then
        self._gx, self._gy = x, y
        self.wibox:geometry {
            x = x,
            y = y,
            width = self.vis,
            height = self.vis,
        }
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

-- Stop the drive timer and hide the wibox. Used when switching modes.
-- (awesome 4.3's gears.timer has no finish(); stop() is the port.)
function box:destroy()
    self:close_menu()
    -- Stop an active mousegrabber: a grab in progress while switching modes
    -- or tearing down would otherwise keep running on a dead actor.
    if self.grabbing then
        pcall(mousegrabber.stop)
        self.grabbing = false
        self.grab_side = nil
    end
    if self.timer then self.timer:stop() end
    if self.wibox then self.wibox.visible = false end
    self.spawned = false
end

-- Show or hide the box's wiboxes (and any open menu).
-- Used by the fullscreen tracker: when a fullscreen window covers the screen,
-- the physics actor is hidden so it doesn't paint over the fullscreen client.
function box:set_visible(visible)
    if self.wibox then self.wibox.visible = visible end
    if self._menu then self._menu.visible = visible end
    -- A hidden actor must not keep following the mouse invisibly; release any
    -- active grab so the body stops tracking the cursor.
    if not visible and self.grabbing then
        pcall(mousegrabber.stop)
        self.grabbing = false
        self.grab_side = nil
        self.grab_lx, self.grab_ly = 0, 0
        self.phys.vx, self.phys.vy, self.phys.omega = 0, 0, 0
    end
end

-- Right-click context menu. Replaces awful.menu: a tiny wibox with a vertical
-- stack of clickable rows. No mousegrabber is involved, so the menu can never
-- trap or block mouse input (awful.menu runs an internal grabber to catch
-- outside clicks, which fights our grab() grabber and freezes the pointer).
-- Esc or re-clicking the box closes it.
function box:show_menu()
    if self._menu then
        self:close_menu()
        return
    end
    if not self.context_actions then
        self:respawn()
        return
    end

    local coords = mouse.coords()
    local wa = self.screen.workarea
    local row_h, pad = 26, 5
    local width, height = 190, #self.context_actions * row_h + 2 * pad

    local m = wibox {
        screen = self.screen,
        ontop = true,
        visible = true,
        x = math.min(coords.x + 4, wa.x + wa.width - width),
        y = math.min(coords.y + 4, wa.y + wa.height - height),
        width = width,
        height = height,
        bg = "#262626f2",
        border_width = 1,
        border_color = "#6b6b6b",
    }
    self._menu = m

    local rows = wibox.layout.fixed.vertical()
    for _, item in ipairs(self.context_actions) do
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
        rows:add(wibox.container.margin(row, 10, 10, 4, 4))
    end
    -- Right-clicking the menu background also closes it.
    m:buttons(gears.table.join(awful.button({}, 3, function() self:close_menu() end)))
    m:set_widget(rows)
end

function box:close_menu()
    if self._menu then
        self._menu.visible = false
        self._menu = nil
    end
end

-- Per-screen obstacle cache. The heavy scan (client.get + geometry per
-- client) only runs when a relevant property changes (signals wired in
-- init.lua call box.invalidate_obstacles) or at most every 0.5s as a safety
-- net for unmodeled changes (workarea, stacking). Static windows -- the
-- common case -- hit the cache every frame, so we avoid scanning all clients
-- 120× per second per actor.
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
        st = { dirty = true, list = nil, track = {}, occ = {}, seen = {},
               last_build = 0 }
        obstacle_state[idx] = st
    end
    local t = now()
    -- Rebuild on a dirty flag (set by client/screen signals) or, as a safety
    -- net for changes we don't get an explicit signal for, at most every 0.5s.
    if st.dirty or (t - st.last_build) > 0.5 then
        st.list = box._build_obstacles(self.screen, st)
        st.dirty = false
        st.last_build = t
    end
    return st.list
end

-- Build the obstacle list for `screen` (called only on cache miss). The screen
-- edges act as thick walls (a typical fling moves the box only a few px per
-- sub-step, so 8px walls hold; a box that escapes is caught by the off-screen
-- recovery in step()). Each visible FLOATING window becomes one or more
-- collision obstacles carrying its per-second velocity (tracked across
-- rebuilds). Parts of a floating window that are VISUALLY OBSCURED by a fixed
-- (non-floating) window stacked above it are not collidable: client.get(...,
-- true) returns clients top-to-bottom, so the fixed windows already walked
-- are exactly the occluders above the floating window about to be emitted;
-- each float is carved (axis-aligned rectangle subtraction) into its visible
-- pieces only.
function box._build_obstacles(screen, st)
    local a = screen.workarea
    local w = 8
    local list = {
        { x = a.x - w, y = a.y, w = w, h = a.height, vx = 0, vy = 0 },       -- left
        { x = a.x + a.width, y = a.y, w = w, h = a.height, vx = 0, vy = 0 },  -- right
        { x = a.x, y = a.y - w, w = a.width, h = w, vx = 0, vy = 0 },        -- ceiling
        { x = a.x, y = a.y + a.height, w = a.width, h = w, vx = 0, vy = 0 },  -- floor
    }
    local n = 5

    local track, occ, seen = st.track, st.occ, st.seen
    for k in pairs(seen) do seen[k] = nil end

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
                local win = { x = g.x, y = g.y, w = g.width, h = g.height }

                -- Only the unobscured pieces collide.
                local pieces = (oc > 0 and carve.subtract(win, occ, oc))
                              or { win }
                for i = 1, #pieces do
                    local p = pieces[i]
                    list[n] = { x = p.x, y = p.y, w = p.w, h = p.h,
                                vx = vx, vy = vy }
                    n = n + 1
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
        self.phys.cx, self.phys.cy = px, py
    else
        -- Pendulum: rod from the pivot (cursor) to the box center, length
        -- = distance from the center to the grabbed anchor point. phi is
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
-- in the box's local frame. Returns the side and the anchor point (the
-- point on that face that stays glued to the cursor while dragging).
function box:classify_grab(lx, ly)
    local hw, hh = self.hw, self.hh
    local clampx = function(v) return math.max(-hw, math.min(v, hw)) end
    local clampy = function(v) return math.max(-hh, math.min(v, hh)) end
    local inner = math.min(hw, hh)

    if lx * lx + ly * ly <= (0.15 * inner) * (0.15 * inner) then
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
    -- Cursor position in the box's rotating local frame.
    local lx = cos_a * dx + sin_a * dy
    local ly = -sin_a * dx + cos_a * dy

    self.grab_side, self.grab_lx, self.grab_ly = self:classify_grab(lx, ly)
    self.grab_dist = math.sqrt(self.grab_lx * self.grab_lx
                             + self.grab_ly * self.grab_ly)
    self.grab_mx, self.grab_my = coords.x, coords.y
    self.pend_w = 0
    self.pivot_samples = {}
    self.phys.vx, self.phys.vy = 0, 0
    self.phys.omega = 0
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

    -- If the body was dragged into geometry while held (it never collides
    -- during a grab), ease it free on release so it doesn't pop violently.
    physics.unclip(self.phys, self:obstacles(), self.config)
end

return box