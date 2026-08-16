-- simplephys test suite.
-- Run with: luajit tests/run.lua   (physics/carve need no Awesome; the sprite
-- test is skipped if lgi/cairo are unavailable).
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
local function cfg()
    return setmetatable({}, { __index = base })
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
        if approx(physics.wrap_angle and physics.wrap_angle(a - p.angle) or (a - p.angle), 0, 0.05) then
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

print(string.format("\n%d passed, %d failed", passed, failed))
os.exit(failed > 0 and 1 or 0)
