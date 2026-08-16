-- simplephys.carve
-- Axis-aligned rectangle subtraction, used to mask floating-window
-- obstacles against the fixed windows stacked above them: the box must
-- only collide with the parts of a floating window that are not obscured
-- by a fixed window. No awesome dependencies (plain lua, no trig).

local carve = {}

local function max2(a, b) return a > b and a or b end
local function min2(a, b) return a < b and a or b end

-- Carve the rectangles in `occ[1..oc]` out of `win` ({x,y,w,h}) and return
-- the surviving pieces as a list of {x,y,w,h} tables (fresh tables; `win`
-- and the occ entries are not mutated). Overlapping occluders are handled
-- by splitting each surviving piece in turn, so the result is the exact
-- set difference win \ (union of occ). If a piece is fully covered it
-- produces no strips and simply disappears. `minsz` (default 2) discards
-- tiny sliver pieces, which would otherwise create 1px collision seams.
function carve.subtract(win, occ, oc, minsz)
    minsz = minsz or 2
    local function keep(p)
        return p.w >= minsz and p.h >= minsz
    end
    local function add(out, x, y, w, h)
        if w >= minsz and h >= minsz then
            out[#out + 1] = { x = x, y = y, w = w, h = h }
        end
    end
    local work = { win }
    for i = 1, oc do
        local cv = occ[i]
        local cvx1 = cv.x + cv.w
        local cvy1 = cv.y + cv.h
        local nxt = {}
        for j = 1, #work do
            local p = work[j]
            local px1 = p.x + p.w
            local py1 = p.y + p.h
            local ix0 = max2(p.x, cv.x)
            local iy0 = max2(p.y, cv.y)
            local ix1 = min2(px1, cvx1)
            local iy1 = min2(py1, cvy1)
            if ix0 < ix1 and iy0 < iy1 then
                -- Four surrounding strips: left, right, top, bottom.
                if p.x < ix0 then
                    add(nxt, p.x, p.y, ix0 - p.x, p.h)
                end
                if ix1 < px1 then
                    add(nxt, ix1, p.y, px1 - ix1, p.h)
                end
                if p.y < iy0 then
                    add(nxt, ix0, p.y, ix1 - ix0, iy0 - p.y)
                end
                if iy1 < py1 then
                    add(nxt, ix0, iy1, ix1 - ix0, py1 - iy1)
                end
            else
                if keep(p) then nxt[#nxt + 1] = p end
            end
        end
        work = nxt
        if #work == 0 then break end
    end
    return work
end

return carve