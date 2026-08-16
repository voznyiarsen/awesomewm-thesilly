-- simplephys.sprite
-- Load a PNG and compute the tight bounding box of its opaque pixels, plus
-- the convex hull (DOP) of those pixels. A physics body collides as that
-- DOP polygon (SAT projects its own edge normals), and the sprite's alpha
-- channel doubles as the wibox shape mask -- painting the alpha onto the
-- 1-bit shape surface yields the EXACT silhouette (transparent holes
-- included), so no black pseudo-transparency background bleeds around or
-- inside the figure. Loading also returns a paint closure so the renderer
-- draws the sprite centred on the body and rotated about its bbox centre,
-- with NEAREST filtering for crisp pixel-art upscaling.
--
-- Uses lgi + cairo to decode the PNG and scan the alpha channel. On
-- LuaJIT (standard AwesomeWM) the raw pixel buffer is read directly via
-- FFI. On non-LuaJIT Awesome builds (C Lua 5.3/5.4) FFI is unavailable,
-- so the PNG is written to a temp file, its IDAT chunk is zlib-decoded
-- via GIO's ZlibDecompressor, and the alpha channel is scanned from the
-- rebuilt pixel buffer. If neither path can produce pixel data, poly is
-- nil and the caller falls back to a box body (with a warning).
--
-- NOTE: The collision hull is always a CONVEX hull (Andrew's monotone
-- chain). Concave transparent cutouts -- gaps between limbs, ears, etc --
-- are bridged by the convex boundary. The visual window shape mask still
-- uses the exact alpha channel (holes included); only the physics
-- collision shape is the convex envelope. This is a deliberate
-- performance/stability tradeoff: true concave decomposition would
-- require multiple convex polygons and multi-contact SAT, which is out
-- of scope for a single-body demo.

local cairo_ok, lgi = pcall(require, "lgi")
local cairo
if cairo_ok then cairo = lgi.cairo end
local ffi_ok, ffi = pcall(require, "ffi")

local Gio, GL = nil, nil
if cairo_ok then
    Gio = lgi.Gio
    GL = lgi.GLib
end

-- Portability helpers across Lua 5.1 (LuaJIT) .. 5.4.
-- Big-endian unsigned 32-bit read (replaces string.unpack(">I4", ...),
-- which is Lua 5.3+ only).
local function be_u32(s, i)
    local a, b, c, d = s:byte(i, i + 3)
    return ((a * 256 + b) * 256 + c) * 256 + d
end

local sprite = {}

-- ARGB32 in cairo is stored little-endian as B,G,R,A, so the alpha byte of
-- pixel (x,y) is at data + y*stride + x*4 + 3. (On big-endian cairo builds the
-- order would differ; if no alpha is ever found the whole image is treated as
-- opaque -- a safe fallback.)
local function pixel_alpha(p, stride, x, y)
    local o = y * stride + x * 4
    return p[o + 3] + 0
end

-- =============================================================================
-- LGI fallback: decode a PNG surface into an alpha-channel pixel reader
-- without FFI, using GIO's ZlibDecompressor for IDAT decompression.
-- =============================================================================

-- PNG unfilter: reconstruct filter-byte-encoded scanlines into raw pixels.
-- PNG applies per-byte filters; we need the reconstructed data to read
-- alpha values accurately.
local function png_paeth(a, b, c)
    local p = a + b - c
    local pa, pb, pc = math.abs(p - a), math.abs(p - b), math.abs(p - c)
    if pa <= pb and pa <= pc then return a
    elseif pb <= pc then return b
    else return c end
end

-- Unfilter raw PNG IDAT data into a contiguous string of pixels
-- (no filter bytes, no row stride padding beyond the raw pixel bytes).
-- colortype determines bytes-per-pixel (bpp):
--   0 (grayscale)     -> 1, no alpha
--   2 (RGB)           -> 3, no alpha
--   3 (palette)       -> 1, index into PLTE
--   4 (gray + alpha)  -> 2, has alpha
--   6 (RGBA)          -> 4, has alpha
-- Returns: string, sw, sh, bpp, alpha_offset, has_alpha
local function png_unfilter(raw, width, height, colortype)
    local bpp
    local alpha_offset
    local has_alpha
    if colortype == 6 then
        bpp, alpha_offset, has_alpha = 4, 3, true
    elseif colortype == 4 then
        bpp, alpha_offset, has_alpha = 2, 1, true
    elseif colortype == 0 then
        bpp, alpha_offset, has_alpha = 1, 0, false
    elseif colortype == 2 then
        bpp, alpha_offset, has_alpha = 3, 0, false
    elseif colortype == 3 then
        bpp, alpha_offset, has_alpha = 1, 0, false
    else
        return nil, width, height, 0, 0, false
    end

    local out = {}
    local prev = {}  -- previous reconstructed row (as byte table)
    local i = 1  -- 1-indexed position in decompressed raw data
    for y = 0, height - 1 do
        local filter = raw:byte(i) or 0
        i = i + 1
        local row = {}
        for x = 0, width * bpp - 1 do
            local fb = raw:byte(i) or 0
            i = i + 1
            local a = (x >= bpp) and row[x - bpp + 1] or 0
            local b = prev[x + 1] or 0
            local c = (x >= bpp and prev[x - bpp + 1]) or 0
            local recon
            if filter == 0 then
                recon = fb
            elseif filter == 1 then
                recon = (fb + a) % 256
            elseif filter == 2 then
                recon = (fb + b) % 256
            elseif filter == 3 then
                recon = (fb + math.floor((a + b) / 2)) % 256
            elseif filter == 4 then
                recon = (fb + png_paeth(a, b, c)) % 256
            else
                recon = fb
            end
            row[x + 1] = recon
        end
        -- Build the row string without table.unpack, which is missing on
        -- Lua 5.1 / LuaJIT and can overflow the C stack for wide images.
        local chars = {}
        for k = 1, #row do
            chars[k] = string.char(row[k])
        end
        out[#out + 1] = table.concat(chars)
        prev = row
    end
    return table.concat(out), width, height, bpp, alpha_offset, has_alpha
end

-- Decode a cairo ImageSurface to an alpha-channel pixel reader via LGI.
-- Writes the surface to a temp PNG, parses chunks, decompresses IDAT with
-- GIO's ZlibDecompressor, unfilters, and returns a function (x, y) -> alpha.
-- Returns nil + error message on failure.
local function lgi_pixel_reader(surf, path)
    if not (Gio and GL) then
        return nil, "GIO/GLib unavailable for FFI-free PNG decode"
    end

    local tmp_id = math.random(0, 999999)
    local tmp_png = "/tmp/simplephys_" .. tmp_id .. ".png"
    local tmp_idat = "/tmp/simplephys_" .. tmp_id .. ".idat"

    local ok, result = pcall(function()
        -- 1. Write surface to PNG temp file
        surf:write_to_png(tmp_png)

        -- 2. Read PNG file contents
        local gf = Gio.File.new_for_path(tmp_png)
        local png_data = gf:load_contents(nil)

        -- 3. Parse PNG to find IHDR and IDAT
        local offset = 9
        local ihdr_str, idat_str
        while offset <= #png_data - 8 do
            local length = be_u32(png_data, offset)
            local chunk_type = png_data:sub(offset + 4, offset + 7)
            if offset + 8 + length + 4 > #png_data then break end
            if chunk_type == "IHDR" then
                ihdr_str = png_data:sub(offset + 8, offset + 8 + length - 1)
            elseif chunk_type == "IDAT" then
                idat_str = (idat_str or "") ..
                    png_data:sub(offset + 8, offset + 8 + length - 1)
            elseif chunk_type == "IEND" then
                break
            end
            offset = offset + 8 + length + 4
        end
        if not ihdr_str then error("no IHDR chunk") end

        local width = be_u32(ihdr_str, 1)
        local height = be_u32(ihdr_str, 5)
        local colortype = ihdr_str:byte(10)

        -- 4. Write IDAT to temp file
        local tf = io.open(tmp_idat, "wb")
        tf:write(idat_str)
        tf:close()

          -- 5. Decompress IDAT zlib stream via GIO
          --    NOTE: use read_bytes (returns GLib.Bytes) + get_data rather
          --    than Gio.InputStream.read (returns string), because lgi's
          --    marshal of the out-parameters for read() triggers an internal
          --    assert in this environment ("marshal.c: assertion failed:
          --    size > 0") that aborts the process and bypasses pcall.
          local gf_idat = Gio.File.new_for_path(tmp_idat)
          local idat_bytes = gf_idat:load_bytes(nil)
          local mi = Gio.MemoryInputStream.new_from_bytes(idat_bytes)
          local zd = Gio.ZlibDecompressor.new(0)  -- 0 = GZ_FORMAT_ZLIB
          local cs = Gio.ConverterInputStream.new(mi, zd)

          local chunks = {}
          repeat
              local db = cs:read_bytes(65536, nil)
              if not db then break end
              local data = db:get_data()
              if not data or #data == 0 then break end
              chunks[#chunks + 1] = data
          until false
          local raw = table.concat(chunks)

        -- 6. Unfilter scanlines
        local pixels, pw, ph, bpp, alpha_off, has_alpha =
            png_unfilter(raw, width, height, colortype)
        if not pixels then error("unsupported PNG colortype: " .. colortype) end

        -- 7. Return pixel reader closure
        if has_alpha then
            return function(x, y)
                local idx = (y * pw + x) * bpp + alpha_off
                return pixels:byte(idx + 1) or 0
            end
        else
            -- Colortypes 0, 2, 3: no alpha channel, all opaque
            return function() return 255 end
        end
    end)

    -- Cleanup temp files (the reader closure captures the in-memory pixel
    -- string, not the temp files, so this is safe to do immediately).
    pcall(function() os.remove(tmp_png) end)
    pcall(function() os.remove(tmp_idat) end)

    if not ok then
        return nil, tostring(result)
    end
    -- On success, `result` is the pixel-reader closure returned from
    -- inside the pcall.
    if type(result) == "function" then
        return result, nil
    end
    return nil, "unknown error in LGI PNG decode"
end

-- path: filesystem path to the PNG. scale: optional uniform scale (1 = native
-- bbox pixels). Returns nil + error on failure.
function sprite.load(path, scale)
    scale = scale or 1
    if not scale or scale <= 0 then
        return nil, "sprite scale must be positive"
    end
    if not cairo_ok or not cairo.ImageSurface then
        return nil, "lgi cairo unavailable"
    end
    local ok, surf = pcall(cairo.ImageSurface.create_from_png, path)
    if not ok or not surf then
        return nil, "could not load sprite: " .. tostring(path)
    end
    local sw, sh = surf:get_width(), surf:get_height()
    if sw == 0 or sh == 0 then
        return nil, "sprite loaded empty (check path): " .. tostring(path)
    end

    -- Pixel reader: a closure (x, y) -> alpha, or nil if unavailable.
    -- FFI path reads the raw ARGB32 buffer directly. LGI fallback
    -- decodes the PNG via GIO ZlibDecompressor + unfiltering.
    local pixel_alpha_fn = nil
    if ffi_ok and surf.get_data then
        local ptr = surf:get_data()
        if ptr then
            local p = ffi.cast("uint8_t*", ptr)
            local stride = surf:get_stride()
            -- RGB24 surfaces have no alpha byte, so the ARGB32 reader would
            -- see alpha==0 for every pixel and treat the image as fully
            -- transparent. Detect that format and treat it as opaque.
            local format = surf:get_format()
            if format == cairo.Format.RGB24 then
                pixel_alpha_fn = function() return 255 end
            else
                pixel_alpha_fn = function(x, y)
                    return pixel_alpha(p, stride, x, y)
                end
            end
        end
    end

    if not pixel_alpha_fn then
        -- FFI unavailable or get_data returned nil: try LGI fallback
        local reader, lgi_err = lgi_pixel_reader(surf, path)
        if reader then
            pixel_alpha_fn = reader
        else
            print("[simplephys] warning: no pixel data for sprite "
                  .. tostring(path) .. " (" .. tostring(lgi_err) .. "); "
                  .. "collision will fall back to full-image rectangle")
        end
    end

    -- Tight bbox of opaque texels.
    local bw, bh, bx0, by0 = sw, sh, 0, 0
    if pixel_alpha_fn then
        local minx, miny, maxx, maxy = sw - 1, sh - 1, -1, -1
        for y = 0, sh - 1 do
            for x = 0, sw - 1 do
                if pixel_alpha_fn(x, y) > 0 then
                    if x < minx then minx = x end
                    if x > maxx then maxx = x end
                    if y < miny then miny = y end
                    if y > maxy then maxy = y end
                end
            end
        end
        if maxx >= 0 then
            bx0 = minx
            by0 = miny
            bw = maxx - minx + 1
            bh = maxy - miny + 1
        else
            -- No opaque texel: there is no meaningful collision body, so let
            -- the caller fall back to a coloured box rather than silently
            -- using the full image rectangle.
            return nil, "sprite has no opaque pixels"
        end
    end

    -- Bbox centre (native surface pixels): the rotation pivot when painted.
    local cx = bx0 + bw / 2
    local cy = by0 + bh / 2

    -- Convex hull (Andrew's monotone chain) of the opaque pixels' corners,
    -- mapped to local body coordinates: origin at the bbox centre, units
    -- already multiplied by `scale` (the same space the physics body uses).
    -- This is the sprite's DOP: a tight CONVEX polygon whose edges are the
    -- silhouette's own edge directions, used for BOTH the collision shape
    -- (physics.sat projects polygon edge normals) and the window shape mask
    -- (so no black pseudo-transparency background bleeds around the figure).
    --
    -- Limitation: concave sprites (transparent gaps between limbs, ears,
    -- etc.) are bridged by the convex hull. The visual mask still uses the
    -- exact alpha channel; only the physics collision shape is convex.
    local function build_poly()
        -- Only silhouette BOUNDARY pixels matter for the convex hull; interior
        -- opaque pixels can never be on the hull, so skipping them cuts the
        -- input size (and the sort cost) dramatically for large sprites.
        local xlo, xhi = bx0, bx0 + bw - 1
        local ylo, yhi = by0, by0 + bh - 1
        local function is_opaque(x, y)
            if x < xlo or y < ylo or x > xhi or y > yhi then
                return false
            end
            return pixel_alpha_fn(x, y) > 0
        end
        local function is_boundary(x, y)
            return not is_opaque(x - 1, y)
                or not is_opaque(x + 1, y)
                or not is_opaque(x, y - 1)
                or not is_opaque(x, y + 1)
        end
        local pts = {}
        for y = by0, by0 + bh - 1 do
            for x = bx0, bx0 + bw - 1 do
                if pixel_alpha_fn(x, y) > 0 and is_boundary(x, y) then
                    local x0 = (x - cx) * scale
                    local y0 = (y - cy) * scale
                    local x1 = (x + 1 - cx) * scale
                    local y1 = (y + 1 - cy) * scale
                    pts[#pts + 1] = { x = x0, y = y0 }
                    pts[#pts + 1] = { x = x1, y = y0 }
                    pts[#pts + 1] = { x = x0, y = y1 }
                    pts[#pts + 1] = { x = x1, y = y1 }
                end
            end
        end
        if #pts < 4 then return nil end
        table.sort(pts, function(a, b)
            return a.x < b.x or (a.x == b.x and a.y < b.y)
        end)
        local function cross(o, a, b)
            return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x)
        end
        local lower, upper = {}, {}
        for _, p in ipairs(pts) do
            while #lower >= 2 and cross(lower[#lower - 1], lower[#lower], p) <= 0 do
                table.remove(lower)
            end
            lower[#lower + 1] = p
        end
        for i = #pts, 1, -1 do
            local p = pts[i]
            while #upper >= 2 and cross(upper[#upper - 1], upper[#upper], p) <= 0 do
                table.remove(upper)
            end
            upper[#upper + 1] = p
        end
        table.remove(upper)
        table.remove(lower)
        for i = 1, #upper do
            lower[#lower + 1] = upper[i]
        end
        if #lower < 3 then return nil end
        return lower
    end

    -- Paint the sprite onto `cr`, centred on its bbox centre (the body origin).
    -- The caller is expected to have already translated to the body centre and
    -- rotated by the body angle (and to have clipped to the bbox if the
    -- transparent border should be masked out); this just drops the textured
    -- pixels in place at the sprite's stored scale. NEAREST filtering keeps
    -- pixel-art crisp when scaled up (no bilinear smudging).
    local function paint(cr)
        cr:save()
        cr:translate(-cx * scale, -cy * scale)
        cr:scale(scale, scale)
        cr:set_source_surface(surf, 0, 0)
        cr:get_source():set_filter(cairo.Filter.NEAREST)
        cr:paint()
        cr:restore()
    end

    local poly = pixel_alpha_fn and build_poly()

    return {
        surface = surf,
        sw = sw, sh = sh,
        bw = bw * scale, bh = bh * scale,   -- the body's collision extents
        cx = cx, cy = cy,                   -- bbox centre (native pixels)
        scale = scale,
        poly = poly,                        -- DOP hull: {x,y}[] in body coords
        paint = paint,
    }
end

return sprite
