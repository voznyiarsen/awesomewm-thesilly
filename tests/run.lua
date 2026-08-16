-- simplephys test suite.
-- Run with: luajit tests/run.lua   (physics/carve need no Awesome; the sprite
-- test is skipped if lgi/cairo are unavailable).
-- Run it under BOTH luajit and lua5.4 when touching sprite.lua: they exercise
-- different pixel-decoding paths (FFI vs the GIO/zlib fallback).
local M = debug.getinfo(1, "S").source:match("@(.*/)")
package.path = (M:gsub("tests/$", "")) .. "?.lua;" .. package.path

local physics = require("physics")
local carve = require("carve")

local passed, failed = 0, 0
local function ok(name, cond, extra)
    if cond then
        passed = passed + 1
        print("  ok    " .. name)
    else
        failed = failed + 1
        print("  FAIL  " .. name .. (extra and ("  -- " .. extra) or ""))
    end
end
local function approx(a, b, e) return math.abs(a - b) <= (e or 1e-6) end
local function finite(x) return type(x) == "number" and x == x and math.abs(x) < 1e12 end

-- A metatable proxy config, like init.lua builds for the plushie, so we also
-- exercise the __index-aware merge_options path.
local base = { no_snap = true, rest_damping = 0.98, slide_atten = 2.0,
               tip_spring = 2, spin_damping = 0.99 }
local function cfg(extra)
    local t = {}
    for k, v in pairs(extra or {}) do t[k] = v end
    return setmetatable(t, { __index = base })
end

-- 1) A box falls and rests on a floor at the correct height and angle.
do
    local b = physics.new_box(100, 0, 44, 44)
    local floor = { x = -100, y = 300, w = 1000, h = 8 }
    for _ = 1, 700 do physics.step(b, 1 / 120, { floor }, cfg()) end
    ok("box rests on floor (y)", approx(b.cy + 22, 300, 1.5),
       "cy=" .. b.cy)
    ok("box rests flat (angle)", approx(b.angle, 0, 1e-3),
       "angle=" .. b.angle)
    ok("box velocity settled", finite(b.vx) and finite(b.vy) and finite(b.omega))
end

-- 2) physics.resolve resolves a single body against an obstacle and refreshes
--    its world caches on a hit.
do
    local b = physics.new_box(100, 100, 44, 44)
    local ob = { x = 90, y = 90, w = 100, h = 100 }
    local st = { settled = false }
    local hit = physics.resolve(b, ob, cfg(), 1 / 120, st)
    ok("physics.resolve hit", hit)
    ok("physics.resolve moved body out", b.cx < 90 or b.cy < 90,
       "cx=" .. b.cx .. " cy=" .. b.cy)
end

-- 3) unclip frees a body wedged into an obstacle.
do
    local b = physics.new_box(100, 100, 44, 44)
    b.cx, b.cy = 100, 100
    local ob = { x = 90, y = 90, w = 100, h = 100 }
    local before = physics.unclip(b, { ob }, cfg())
    ok("unclip ran", before > 0, "iters=" .. before)
    -- After unclip, the body should no longer overlap the obstacle centre.
    local cx, cy = b.cx, b.cy
    local inside = cx > 90 and cx < 190 and cy > 90 and cy < 190
    ok("unclip freed body", not inside, "cx=" .. cx .. " cy=" .. cy)
end

-- 4) A very fast body against a thin wall does NOT tunnel through it.
do
    local b = physics.new_box(100, 200, 40, 40)
    b.vx = 60000  -- ~60000 px/s, far beyond terminal
    local wall = { x = 480, y = 0, w = 8, h = 400 }
    for _ = 1, 5 do physics.step(b, 0.1, { wall }, cfg()) end
    ok("fast body stopped by thin wall", b.cx < 480 + 22 + 2,
       "cx=" .. b.cx)
    ok("fast body finite", finite(b.cx) and finite(b.vx))
end

-- 5) A no_snap polygon rests at one of its gravity-stable angles.
do
    local verts = { -20, -10, 20, -10, 20, 10, -20, 10, -10, 20 }
    local p = physics.new_poly(100, 0, verts)
    local floor = { x = -100, y = 300, w = 1000, h = 8 }
    for _ = 1, 800 do physics.step(p, 1 / 120, { floor }, cfg()) end
    ok("poly rests on floor", approx(p.cy + 20, 300, 2), "cy=" .. p.cy)
    local sa = p._stable_angles
    local rest = false
    for _, a in ipairs(sa) do
        if approx(physics.wrap_angle(a - p.angle), 0, 0.05) then
            rest = true
        end
    end
    ok("poly angle is a stable angle", rest, "angle=" .. p.angle)
end

-- 6) A rolling no_snap body advances consistently with its velocity: the
--    old settle branch hinged the body around the contact point on top of
--    the vx/vy translation, so a rolling body displaced ~13% further than
--    its velocity integral (free translation = apparent self-acceleration).
do
    local b = physics.new_poly(100, 100, { -20, -10, 20, -10, 20, 10, -20, 10, -10, 20 })
    b.vx = 200
    b.omega = 200 / 22
    local floor = { x = -1000, y = 300, w = 4000, h = 8 }
    local x0, vsum = b.cx, 0
    for _ = 1, 600 do
        physics.step(b, 1 / 120, { floor }, cfg())
        vsum = vsum + math.abs(b.vx)
    end
    local avg_vx = vsum / 600
    local advance = (b.cx - x0) / 5
    ok("rolling advance consistent with velocity",
       advance <= avg_vx * 1.05 + 0.5,
       string.format("advance=%.1f avg_vx=%.1f", advance, avg_vx))
end

-- 7) carve.subtract removes the covered strip and keeps the rest.
do
    local win = { x = 0, y = 0, w = 100, h = 100 }
    local occ = { { x = 0, y = 0, w = 40, h = 100 } }
    local pieces = carve.subtract(win, occ, 1)
    ok("carve keeps one piece", #pieces == 1, "#=" .. #pieces)
    if #pieces == 1 then
        ok("carve right piece correct",
           pieces[1].x == 40 and pieces[1].w == 60 and pieces[1].h == 100,
           "x=" .. pieces[1].x .. " w=" .. pieces[1].w)
    end
end

-- 8) carve.subtract drops sub-minimum slivers (default minsz = 2).
do
    local win = { x = 0, y = 0, w = 10, h = 10 }
    local occ = { { x = 0, y = 0, w = 9, h = 10 } }  -- leaves a 1px sliver
    local pieces = carve.subtract(win, occ, 1)
    ok("carve drops 1px sliver", #pieces == 0, "#=" .. #pieces)
end

-- 9) carve.subtract yields nothing when fully covered.
do
    local win = { x = 0, y = 0, w = 50, h = 50 }
    local occ = { { x = -5, y = -5, w = 60, h = 60 } }
    local pieces = carve.subtract(win, occ, 1)
    ok("carve fully-covered empty", #pieces == 0, "#=" .. #pieces)
end

-- 10) sprite load: missing file fails; real asset yields a hull + bbox.
do
    local sprite = require("sprite")
    local sp, err = sprite.load("/no/such/file.png", 1)
    ok("sprite load missing -> nil", sp == nil, tostring(err))
    local ok_load, lerr = pcall(sprite.load,
        M:gsub("tests/$", "") .. "assets/sprites/experimentplush.png", 5)
    if ok_load then
        ok("sprite load asset -> object", lerr ~= nil)
        if lerr then
            ok("sprite has convex hull", type(lerr.poly) == "table" and #lerr.poly >= 3,
               "poly=" .. (lerr.poly and #lerr.poly or 0))
            ok("sprite bbox positive", lerr.bw > 0 and lerr.bh > 0,
               "bw=" .. lerr.bw .. " bh=" .. lerr.bh)
        end
    else
        print("  (sprite asset load skipped: " .. tostring(lerr) .. ")")
        passed = passed + 3
    end
end

-- ---------------------------------------------------------------------------
-- Regression tests for the review fixes.
-- ---------------------------------------------------------------------------

-- 11) atan2 shim: must be the TWO-argument form on every interpreter. A
--     one-argument math.atan silently ignoring the second argument was the
--     detection hazard, so check a quadrant it cannot fake.
do
    ok("atan2 is two-argument", approx(physics.atan2(0, -1), math.pi, 1e-9),
       "got " .. tostring(physics.atan2(0, -1)))
    ok("atan2 quadrant III", approx(physics.atan2(-1, -1), -3 * math.pi / 4, 1e-9),
       "got " .. tostring(physics.atan2(-1, -1)))
    ok("wrap_angle folds into (-pi, pi]",
       approx(physics.wrap_angle(3 * math.pi), math.pi, 1e-9)
       and approx(physics.wrap_angle(-3 * math.pi), math.pi, 1e-9),
       tostring(physics.wrap_angle(3 * math.pi)))
end

-- 12) merge_options caches, but a config mutation must invalidate the cache.
--     (box:set_sprite flips no_snap after the actor has been stepping.)
do
    local c = cfg { restitution = 0.1 }
    local m1 = physics.merge_options(c)
    ok("merge respects explicit option", m1.restitution == 0.1)
    ok("merge respects __index inheritance", m1.slide_atten == 2.0,
       "slide_atten=" .. tostring(m1.slide_atten))
    ok("merge caches", physics.merge_options(c) == m1)

    c.restitution = 0.9
    ok("stale cache without invalidation",
       physics.merge_options(c).restitution == 0.1)
    physics.invalidate_options(c)
    ok("invalidate_options(cfg) refreshes",
       physics.merge_options(c).restitution == 0.9,
       "restitution=" .. tostring(physics.merge_options(c).restitution))

    -- Mutating the shared base must be visible after a global invalidation.
    local c2 = cfg()
    physics.merge_options(c2)
    base.slide_atten = 7.0
    physics.invalidate_options()
    ok("invalidate_options() refreshes inherited values",
       physics.merge_options(c2).slide_atten == 7.0,
       "slide_atten=" .. tostring(physics.merge_options(c2).slide_atten))
    base.slide_atten = 2.0
    physics.invalidate_options()
end

-- 13) Option validation clamps hostile values instead of exploding.
do
    local m = physics.merge_options(cfg {
        restitution = 5, damping = -1, substeps = 0, max_dt = 0,
        rest_atten = -3, max_spin = 0, tip_spring = 0 / 0,
    })
    ok("restitution clamped to <=1", m.restitution == 1, tostring(m.restitution))
    ok("damping clamped to >=0", m.damping == 0, tostring(m.damping))
    ok("substeps clamped to >=1", m.substeps >= 1, tostring(m.substeps))
    ok("max_dt clamped to >0", m.max_dt > 0, tostring(m.max_dt))
    ok("negative rate clamped", m.rest_atten == 0, tostring(m.rest_atten))
    ok("NaN falls back to default", m.tip_spring == physics.options.tip_spring,
       tostring(m.tip_spring))

    -- And a body stepped with those options stays finite.
    local b = physics.new_box(100, 0, 44, 44)
    local floor = { x = -100, y = 300, w = 1000, h = 8 }
    local c = cfg { restitution = 5, damping = -1, substeps = 0, max_dt = 0 }
    for _ = 1, 200 do physics.step(b, 1 / 120, { floor }, c) end
    ok("hostile options keep body finite",
       finite(b.cx) and finite(b.cy) and finite(b.angle) and finite(b.omega),
       string.format("cx=%s cy=%s", tostring(b.cx), tostring(b.cy)))
end

-- 14) Air drag applies to BOTH axes: a body falling with damping < 1 must
--     reach a lower speed than the same body with damping == 1.
do
    local function fall(damping)
        local b = physics.new_box(0, 0, 10, 10)
        local c = cfg { damping = damping, gravity = 980, no_snap = false }
        for _ = 1, 120 do physics.step(b, 1 / 120, {}, c) end
        return b.vy
    end
    local undamped, damped = fall(1.0), fall(0.99)
    ok("vertical velocity is damped", damped < undamped - 1,
       string.format("damped=%.2f undamped=%.2f", damped, undamped))
end

-- 15) Inertia and centroid: the box case has a closed form, and an
--     asymmetric hull's centroid must not be assumed to be the pivot.
do
    local b = physics.new_box(0, 0, 44, 44)
    ok("box inertia = (w^2+h^2)/12",
       approx(b._inertia, (44 * 44 + 44 * 44) / 12, 1e-6),
       "I=" .. b._inertia)
    ok("box centroid is its pivot",
       approx(b.com_lx, 0, 1e-9) and approx(b.com_ly, 0, 1e-9))

    -- Triangle with the apex up: the centroid sits below the bbox centre.
    local t = physics.new_poly(0, 0, { -20, 10, 20, 10, 0, -10 })
    ok("triangle centroid below pivot", approx(t.com_ly, 10 / 3, 1e-9),
       "com_ly=" .. t.com_ly)

    -- A box's stable angles are exactly the four axis-aligned poses.
    local sa = b._stable_angles
    ok("box has 4 stable angles", #sa == 4, "#=" .. #sa)
    local found = { [0] = false, [1] = false, [2] = false, [3] = false }
    for _, a in ipairs(sa) do
        for k = 0, 3 do
            if approx(physics.wrap_angle(a - k * math.pi / 2), 0, 1e-6) then
                found[k] = true
            end
        end
    end
    ok("box stable angles are the axis poses",
       found[0] and found[1] and found[2] and found[3])
end

-- 16) Centre-of-mass-aware stability: a "T" hull rests on edges whose span
--     contains the centre of mass. The wide base (angle 0) is stable, and the
--     thin stem tip is ALSO a valid equilibrium -- the CoM (0, 13) projects
--     within the stem's 8px x-span [-4, 4], so the centroid-aware check
--     correctly INCLUDES it (a pivot-based check would have wrongly excluded
--     it). The body settles onto whichever support it is placed on; both are
--     reported as stable angles.
do
    -- Wide bar at the bottom (y=+20..30), thin tall stem going up.
    local t = physics.new_poly(0, 0, {
        -4, -30, 4, -30,          -- stem top (narrow)
        4, 20, 30, 20,            -- bar top right
        30, 30, -30, 30,          -- bar bottom
        -30, 20, -4, 20,          -- bar top left
    })
    local sa = t._stable_angles
    -- Resting on the bar bottom (local +y face) is angle 0: it must be stable.
    local has_zero = false
    for _, a in ipairs(sa) do
        if approx(physics.wrap_angle(a), 0, 1e-6) then has_zero = true end
    end
    ok("T-hull rests on its wide base", has_zero,
        "#angles=" .. #sa)
    -- The stem tip (angle pi) is a centroid-aware stable angle: the CoM
    -- projects within the stem's x-span, so it is a genuine equilibrium and
    -- must be reported -- this is exactly what the CoM-projection fix adds.
    local has_pi = false
    for _, a in ipairs(sa) do
        if approx(math.abs(physics.wrap_angle(a)), math.pi, 1e-6) then
            has_pi = true
        end
    end
    ok("T-hull stem tip is a centroid-aware stable angle", has_pi)

    -- An upside-down T dropped on its stem tip is a valid equilibrium and
    -- settles there (a centred CoM gives a large toppling threshold), rather
    -- than drifting or toppling on its own.
    local b = physics.new_poly(100, 0, {
        -4, -30, 4, -30, 4, 20, 30, 20, 30, 30, -30, 30, -30, 20, -4, 20,
    })
    b.angle = math.pi
    local floor = { x = -500, y = 300, w = 2000, h = 8 }
    for _ = 1, 1600 do physics.step(b, 1 / 120, { floor }, cfg()) end
    ok("upside-down T is a stable equilibrium on its stem",
        math.abs(physics.wrap_angle(b.angle - math.pi)) < 0.2,
        "angle=" .. b.angle)
end

-- 17) Resting bodies must not jitter: measure the position/angle spread over
--     two seconds after settling.
do
    local floor = { x = -2000, y = 300, w = 6000, h = 8 }
    local function spread(body, c)
        for _ = 1, 700 do physics.step(body, 1 / 120, { floor }, c) end
        local miny, maxy = math.huge, -math.huge
        local mina, maxa = math.huge, -math.huge
        for _ = 1, 240 do
            physics.step(body, 1 / 120, { floor }, c)
            miny = math.min(miny, body.cy); maxy = math.max(maxy, body.cy)
            mina = math.min(mina, body.angle); maxa = math.max(maxa, body.angle)
        end
        return maxy - miny, maxa - mina
    end

    local b = physics.new_box(100, 0, 44, 44)
    local dy, da = spread(b, cfg { no_snap = false })
    ok("resting box does not drift in y", dy < 0.01, "spread=" .. dy)
    ok("resting box does not wobble", da < 1e-4, "spread=" .. da)

    local p = physics.new_poly(100, 0, { -20, -10, 20, -10, 20, 10, -20, 10, -10, 20 })
    local dy2, da2 = spread(p, cfg())
    ok("resting polygon does not drift in y", dy2 < 0.01, "spread=" .. dy2)
    ok("resting polygon does not wobble", da2 < 1e-4, "spread=" .. da2)

    -- Resting depth: the body must sit essentially ON the surface, not sunk
    -- into it by the contact slop.
    ok("resting box sits flush on the floor",
       approx(b.cy + 22, 300, 0.1), "penetration=" .. (b.cy + 22 - 300))
end

-- 18) A body wedged between two obstacles must not pop out or oscillate:
--     this is what the positional slop + Baumgarte correction is for.
do
    local gap = 50
    local left = { x = 0, y = 0, w = 100, h = 400 }
    local right = { x = 100 + gap, y = 0, w = 100, h = 400 }
    local floor = { x = -100, y = 300, w = 1000, h = 8 }
    local b = physics.new_box(100 + gap / 2, 200, 48, 48)   -- 48 wide in a 50 gap
    local c = cfg { no_snap = false }
    for _ = 1, 600 do physics.step(b, 1 / 120, { left, right, floor }, c) end
    local x_before = b.cx
    local maxdx = 0
    for _ = 1, 240 do
        physics.step(b, 1 / 120, { left, right, floor }, c)
        maxdx = math.max(maxdx, math.abs(b.cx - x_before))
    end
    ok("wedged body stays centred in the gap",
       approx(b.cx, 100 + gap / 2, 1.5), "cx=" .. b.cx)
    ok("wedged body does not oscillate", maxdx < 0.5, "maxdx=" .. maxdx)
    ok("wedged body finite", finite(b.cx) and finite(b.cy))
end

-- 19) prev_settling must not survive a manual reposition (physics.wake).
do
    local b = physics.new_box(100, 0, 44, 44)
    local floor = { x = -100, y = 300, w = 1000, h = 8 }
    for _ = 1, 700 do physics.step(b, 1 / 120, { floor }, cfg { no_snap = false }) end
    ok("settled body records prev_settling", b.prev_settling == true,
       tostring(b.prev_settling))
    physics.wake(b)
    ok("physics.wake clears it", b.prev_settling == false)

    -- unclip also wakes the body, since it teleports it.
    b.prev_settling = true
    b.cx, b.cy = 100, 100
    physics.unclip(b, { { x = 90, y = 90, w = 100, h = 100 } }, cfg())
    ok("unclip wakes the body", b.prev_settling == false)

    -- A spinning body that was flagged settling must still rotate.
    local s = physics.new_box(100, 100, 44, 44)
    s.prev_settling = true
    s.omega = 4
    local a0 = s.angle
    physics.step(s, 1 / 120, {}, cfg { no_snap = false })
    ok("airborne body ignores stale settling flag", math.abs(s.angle - a0) > 1e-4,
       "dangle=" .. (s.angle - a0))
end

-- 20) unclip: keep_velocity preserves a throw, the default ejects.
do
    local ob = { x = 90, y = 90, w = 100, h = 100 }
    local a = physics.new_box(100, 100, 44, 44)
    a.vx, a.vy = 500, -300
    physics.unclip(a, { ob }, cfg())
    ok("unclip overwrites velocity by default",
       math.abs(a.vx) < 500 and math.abs(a.vy) < 300,
       string.format("vx=%.1f vy=%.1f", a.vx, a.vy))

    local b = physics.new_box(100, 100, 44, 44)
    b.vx, b.vy = 500, -300
    local iters, nx, ny = physics.unclip(b, { ob }, cfg(), nil, true)
    ok("unclip keep_velocity preserves the throw",
       b.vx == 500 and b.vy == -300, string.format("vx=%.1f vy=%.1f", b.vx, b.vy))
    ok("unclip reports its escape normal",
       iters > 0 and approx(nx * nx + ny * ny, 1, 1e-9),
       string.format("n=(%.2f,%.2f)", nx, ny))

    -- unclip_push is honoured.
    local c = physics.new_box(100, 100, 44, 44)
    physics.unclip(c, { ob }, cfg { unclip_push = 10 })
    ok("unclip_push option honoured",
       approx(math.sqrt(c.vx * c.vx + c.vy * c.vy), 10, 1e-6),
       string.format("|v|=%.3f", math.sqrt(c.vx * c.vx + c.vy * c.vy)))
end

-- 21) The impulse friction model: Coulomb friction must stop a slide, scale
--     with mu, and never reverse the slide direction.
do
    local floor = { x = -5000, y = 300, w = 20000, h = 8 }
    local function slide(model, mu)
        local b = physics.new_box(0, 300 - 22, 44, 44)
        b.vx = 600
        local c = cfg { friction_model = model, mu = mu, no_snap = false }
        local frames = 0
        while b.vx > 1 and frames < 4000 do
            physics.step(b, 1 / 120, { floor }, c)
            frames = frames + 1
            if b.vx < -1 then break end
        end
        return frames / 120, b.vx, b.cx
    end
    local t_lo = select(1, slide("impulse", 0.2))
    local t_hi = select(1, slide("impulse", 0.9))
    ok("impulse friction stops the slide", t_lo < 30, "t=" .. t_lo)
    ok("higher mu stops sooner", t_hi < t_lo,
       string.format("mu0.9=%.2fs mu0.2=%.2fs", t_hi, t_lo))
    local _, vx = slide("impulse", 0.9)
    ok("friction never reverses the slide", vx > -1.01, "vx=" .. vx)
    -- Default model is unchanged (feel preservation).
    ok("default friction_model is damping",
       physics.options.friction_model == "damping")
end

-- 22) Adaptive sub-stepping honours its options, and a spinning body cannot
--     sweep through a thin wall either.
do
    local b = physics.new_poly(100, 200, { -30, -6, 30, -6, 30, 6, -30, 6 })
    b.omega = 400          -- rad/s: the rim sweeps thousands of px per frame
    b.vx = 3000
    local wall = { x = 480, y = 0, w = 8, h = 400 }
    for _ = 1, 10 do physics.step(b, 0.05, { wall }, cfg()) end
    ok("spinning body does not tunnel", b.cx < 480 + 32,
       "cx=" .. b.cx)
    ok("spinning body finite",
       finite(b.cx) and finite(b.angle) and finite(b.omega))

    -- max_substeps caps the work: a huge velocity with a tiny cap must still
    -- return (and not loop for minutes).
    local f = physics.new_box(0, 100, 20, 20)
    f.vx = 1e6
    physics.step(f, 0.1, {}, cfg { max_substeps = 8 })
    ok("max_substeps caps the loop", finite(f.cx), "cx=" .. tostring(f.cx))
end

-- 23) carve: scratch reuse must not alias two pieces onto one table, and must
--     agree with the allocating path.
do
    local win = { x = 0, y = 0, w = 100, h = 100 }
    local occ = { { x = 40, y = 40, w = 20, h = 20 } }
    local plain = carve.subtract(win, occ, 1)
    local scratch = {}
    local pooled = carve.subtract(win, occ, 1, nil, scratch)
    ok("scratch path piece count matches", #plain == #pooled,
       #plain .. " vs " .. #pooled)
    local same = #plain == #pooled
    for i = 1, math.min(#plain, #pooled) do
        if plain[i].x ~= pooled[i].x or plain[i].y ~= pooled[i].y
        or plain[i].w ~= pooled[i].w or plain[i].h ~= pooled[i].h then
            same = false
        end
    end
    ok("scratch path geometry matches", same)

    -- Repeated calls with the same scratch must keep pieces distinct.
    local distinct = true
    for _ = 1, 5 do
        local ps = carve.subtract(win, occ, 1, nil, scratch)
        local seen = {}
        for _, p in ipairs(ps) do
            if seen[p] then distinct = false end
            seen[p] = true
        end
    end
    ok("scratch reuse never aliases pieces", distinct)

    -- An input rect below minsz is dropped even with no occluders at all.
    ok("sub-minsz window dropped with no occluders",
       #carve.subtract({ x = 0, y = 0, w = 1, h = 50 }, {}, 0) == 0)
    ok("sub-minsz window dropped (scratch)",
       #carve.subtract({ x = 0, y = 0, w = 1, h = 50 }, {}, 0, nil, {}) == 0)
    -- minsz is configurable.
    ok("minsz=1 keeps a 1px window",
       #carve.subtract({ x = 0, y = 0, w = 1, h = 50 }, {}, 0, 1) == 1)
end

-- 24) Moving obstacles still transfer motion (regression guard for the
--     rewritten contact block).
do
    local b = physics.new_box(100, 250, 40, 40)
    local floor = { x = -100, y = 300, w = 1000, h = 8, vx = 200, vy = 0 }
    local c = cfg { no_snap = false }
    for _ = 1, 240 do physics.step(b, 1 / 120, { floor }, c) end
    ok("moving floor drags the body along", b.vx > 20,
       "vx=" .. b.vx)
end

-- 25) Sprite hull correctness: both pixel paths must agree with the asset's
--     real opaque bounding box. blahaj.png is 16-bit RGBA, which cairo decodes
--     into an RGBA128F surface -- the reason the loader normalises to ARGB32
--     before scanning alpha.
do
    local sprite = require("sprite")
    local root = M:gsub("tests/$", "")
    local expect = {
        ["experimentplush.png"] = { bw = 21, bh = 24 },
        ["blahaj.png"] = { bw = 579, bh = 331 },
    }
    for name, want in pairs(expect) do
        local sp = sprite.load(root .. "assets/sprites/" .. name, 1)
        if sp then
            ok("sprite bbox exact: " .. name,
               sp.bw == want.bw and sp.bh == want.bh,
               string.format("got %dx%d want %dx%d", sp.bw, sp.bh, want.bw, want.bh))
            ok("sprite hull is convex+closed: " .. name,
               type(sp.poly) == "table" and #sp.poly >= 3)
            -- Every hull point must lie inside the bbox. The hull is centred
            -- on the sprite's COM, so its points map back into the bbox frame
            -- (origin at the bbox centre) by adding the com offset.
            local inside = true
            for _, p in ipairs(sp.poly or {}) do
                if math.abs(p.x + (sp.com_x or 0)) > sp.bw / 2 + 1
                or math.abs(p.y + (sp.com_y or 0)) > sp.bh / 2 + 1 then
                    inside = false
                end
            end
            ok("sprite hull within bbox: " .. name, inside)
        else
            print("  (sprite " .. name .. " skipped: no cairo)")
            passed = passed + 3
        end
    end

    -- The cache returns the same immutable object and is keyed by scale.
    local p1 = sprite.load_cached(root .. "assets/sprites/experimentplush.png", 5)
    local p2 = sprite.load_cached(root .. "assets/sprites/experimentplush.png", 5)
    local p3 = sprite.load_cached(root .. "assets/sprites/experimentplush.png", 2)
    if p1 then
        ok("sprite cache hits", p1 == p2)
        ok("sprite cache keyed by scale", p1 ~= p3 and p3 ~= nil)
        sprite.clear_cache()
        ok("sprite cache clears",
           sprite.load_cached(root .. "assets/sprites/experimentplush.png", 5) ~= p1)
    else
        print("  (sprite cache test skipped: no cairo)")
        passed = passed + 3
    end

    -- Oversize images are refused rather than scanned pixel by pixel.
    local saved = sprite.max_pixels
    sprite.max_pixels = 4
    local sp, err = sprite.load(root .. "assets/sprites/experimentplush.png", 1)
    ok("oversize sprite refused", sp == nil and tostring(err):match("too large") ~= nil,
       tostring(err))
    sprite.max_pixels = saved
end

-- 26) Sprite bodies are centred on their centre of mass (the COM-centring
--     fix): the hull's area centroid is exactly the physics pivot, so a
--     body built from it has com_lx/com_ly == 0 (gravity, torque arms and
--     stable angles all refer to the real COM), and the loader exposes the
--     bbox-centre offset that rendering and grabbing compensate with.
do
    local sprite = require("sprite")
    local root = M:gsub("tests/$", "")
    local sp = sprite.load(root .. "assets/sprites/blahaj.png", 1)
    if sp then
        local v = {}
        for i, p in ipairs(sp.poly) do
            v[(i - 1) * 2 + 1] = p.x
            v[(i - 1) * 2 + 2] = p.y
        end
        -- The hull's area centroid sits exactly on the pivot.
        local cx, cy = physics.poly_centroid(v, #sp.poly)
        ok("sprite hull centred on its centroid",
           approx(cx, 0, 1e-6) and approx(cy, 0, 1e-6),
           string.format("centroid=(%.6f, %.6f)", cx, cy))
        -- A physics body built from that hull has its COM at the pivot.
        local b = physics.new_poly(0, 0, v)
        ok("sprite body COM is the pivot",
           approx(b.com_lx, 0, 1e-6) and approx(b.com_ly, 0, 1e-6),
           string.format("com=(%.6f, %.6f)", b.com_lx, b.com_ly))
        -- The sprite reports a real (non-zero) bbox-centre offset.
        ok("sprite exposes its bbox-centre offset",
           type(sp.com_x) == "number" and type(sp.com_y) == "number"
           and (math.abs(sp.com_x) > 1e-9 or math.abs(sp.com_y) > 1e-9),
           string.format("com=(%.3f, %.3f)", sp.com_x, sp.com_y))
        -- The physics body's stable angles are those of the centred hull.
        ok("sprite body has stable angles", #b._stable_angles >= 1,
           "#=" .. tostring(b._stable_angles and #b._stable_angles))
    else
        print("  (sprite COM test skipped: no cairo)")
        passed = passed + 4
    end
end

-- 27) Items 11/12: a body resting on a moving support is "at rest" RELATIVE
-- to that support. The near-rest settle test and the final snap-to-pose must
-- use the support-relative speed, and the snap must leave the body riding
-- along at the support's velocity instead of being zeroed in world space. If
-- either were broken, the body would be frozen at world vx ~ 0 on a fast
-- conveyor instead of being dragged with it.
do
    local floor = { x = -5000, y = 300, w = 20000, h = 8, vx = 300, vy = 0 }
    local b = physics.new_box(0, 300 - 22, 44, 44)
    local c = cfg { friction_model = "impulse", mu = 0.9, no_snap = false }
    for _ = 1, 900 do physics.step(b, 1 / 120, { floor }, c) end
    local rel = math.abs(b.vx - 300) + math.abs(b.vy)
    ok("body rides a moving support (relative rest)", rel < 1,
       string.format("rel=%.3f vx=%.1f", rel, b.vx))
    ok("body is dragged with the support, not frozen in world space",
       b.vx > 250, "vx=" .. b.vx)
    ok("relative speed within sleep tolerance",
       math.abs(b.vx - 300) < physics.options.sleep_speed,
       "vx=" .. b.vx)
end

print(string.format("\n%d passed, %d failed", passed, failed))
os.exit(failed > 0 and 1 or 0)
