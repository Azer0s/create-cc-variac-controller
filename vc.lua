-- Variac voltage controller  (self-contained: calibration + control + TUI)
--
-- create_target line 1 = OUTPUT, line 2 = SOURCE. Ratio space r=out/src
-- so source drift is tracked. Per-speed linear models pick drive speed by
-- error size (16 RPM far, 4 RPM fine). Clutch off = hold.
--
-- Auto-calibrates if no profile exists; CAL button re-runs calibration.
-- Monitor: graph + buttons (LOCK, -/+ target, RUN, RELAY, CAL).
-- Magenta channel fires whenever output <= ZERO_V (hook for battery backup).

-- channels
local BUNDLE_SIDE = "back"
local COL_UP      = colors.yellow
local COL_DOWN    = colors.brown
local COL_RELAY   = colors.green
local COL_SPD4    = colors.white
local COL_SPD8    = colors.lightBlue
local COL_SPD16   = colors.lime
local COL_ZERO    = colors.magenta     -- fires when output <= ZERO_V
local RELAY_ENERGIZE_TO_CONNECT = true

local ROUGH_RPM   = 16
local FINE_RPM    = 4
local SPEEDS      = { 4, 8, 16 }

local OUT_LINE, SRC_LINE = 1, 2
local BATT_LINES = { 3, 4, 5 }     -- three battery banks, shown as percentages
local PROFILE_FILE = "variac_profile.txt"

-- tuning
local SETTLE_MIN  = 0.20
local SETTLE_POLL = 0.15
local SETTLE_MAX  = 4.0
local STEADY_N    = 2
local READ_TRIES  = 5
local AVG_N       = 5
local PULSE_DUR   = 0.30
local BURST       = 3
local MAX_BURSTS  = 200
local STALL_BURSTS= 2

local NAV_DUR_MIN = 0.03
local NAV_DUR_MAX = 0.40
local DEADBAND_V  = 0.4         -- settle tolerance (aim tighter than wake)
local WAKE_V      = 0.7         -- re-engage from frozen when error exceeds this
local TRIM_DUR    = 0.03        -- sub-dmin pulse for ultra-fine creeping (s)
local TRIM_TRIES  = 4           -- how many trim pulses to attempt near target
local STABLE_HITS = 3
local REOPEN_V    = 8.0
local TARGET_STEP = 5
local TARGET_FINE = 1            -- fine +/- step
local TARGET_MIN  = 0
local TARGET_FILE = "variac_target.txt"   -- persisted target voltage
local CYCLE_PAUSE = 0.10
local ZERO_V      = 1.0          -- output <= this => magenta signal on

-- speed thresholds (volts of error). Biased low so the controller spends more
-- time on the fine gear (4 RPM, short pulses) for gentle settling near target.
local SPD16_ABOVE = 40          -- only use 16 RPM when far away
local SPD8_ABOVE  = 15          -- 8 RPM for medium; below 15V use 4 RPM (fine)

-- oscillation detection / settle-and-freeze
local OSC_WINDOW   = 6     -- recent corrections to examine

-- calibration-only
local PROBE_DURS  = { 0.80, 0.50, 0.30, 0.20, 0.12, 0.08, 0.05, 0.03, 0.02,
                      0.015, 0.01, 0.008, 0.006, 0.004, 0.002 }
local REPEATS     = 3

-- peripherals
local target  = peripheral.find("create_target")
assert(target, "create_target peripheral not found")
local monitor = peripheral.find("monitor")
assert(monitor, "monitor peripheral not found (needed for the TUI)")
monitor.setTextScale(0.5)

-- state
local out_mask = 0
local dir_up   = COL_UP
local dir_down = COL_DOWN
local noise    = 0.005
local last_out, last_src = 0, 1

-- profile (filled by load or calibration)
local RMIN, RMAX, RNOISE = 0.02, 0.95, 0.005
local SPD = {}                  -- SPD[rpm] = { k=, d0=, dmin= }

local S = {
    running   = false,
    target_v  = 240,
    locked    = true,           -- target locked until you tap LOCK
    out_v = 0, src_v = 0, ratio = 0, tratio = 0,
    pulse_log = "idle", relay = false, relayManual = false, speed = 0,
    status = "idle", good = 0, bad = 0,
    calibrating = false,
    homeInfo = "not homed",     -- homing summary for the display
    batt = {},                  -- battery bank percentages
    hist = {}, histN = 0,
    -- oscillation detection
    dirHist = {},        -- recent pulse directions (+1 up, -1 down)
    posHist = {},        -- recent {err=abs_v, dir=, side=} for picking best
    frozen = false,      -- settled-on-best, holding until error grows
    frozenErr = 0,
}
local HIST_MAX = 200
local function pushHist(v)
    S.histN = S.histN + 1
    S.hist[((S.histN - 1) % HIST_MAX) + 1] = v
end
local function getHist(count)
    local out = {}
    local n = math.min(S.histN, HIST_MAX)
    for i = n - 1, 0, -1 do
        out[#out+1] = S.hist[((S.histN - 1 - i) % HIST_MAX) + 1]
    end
    if count and #out > count then
        local t = {}
        for i = #out - count + 1, #out do t[#t+1] = out[i] end
        return t
    end
    return out
end

-- output helpers
local function applyMask() redstone.setBundledOutput(BUNDLE_SIDE, out_mask) end
local function setChan(color, on)
    if on then out_mask = colors.combine(out_mask, color)
    else        out_mask = colors.subtract(out_mask, color) end
    applyMask()
end
local function setRelay(connected)
    local energize = (connected == true)
    if not RELAY_ENERGIZE_TO_CONNECT then energize = not energize end
    setChan(COL_RELAY, energize)
    S.relay = connected
end
local function setSpeed(rpm)
    setChan(COL_SPD4,  rpm == 4)
    setChan(COL_SPD8,  rpm == 8)
    setChan(COL_SPD16, rpm == 16)
    S.speed = rpm
end
local function clutchOff()
    setChan(COL_SPD4, false); setChan(COL_SPD8, false); setChan(COL_SPD16, false)
    S.speed = 0
end
local function pulse(color, dur)
    setChan(color, true); sleep(dur or PULSE_DUR); setChan(color, false)
end

-- sensing
local function parseLine(n)
    local line = target.getLine(n)
    if line then
        line = line:gsub(",", "")
        local m = line:match("([%d%.]+)")
        if m then return tonumber(m) end
    end
    return nil
end
local function readPair()
    for _ = 1, 20 do
        local o, s = parseLine(OUT_LINE), parseLine(SRC_LINE)
        if o and s and s > 1 then last_out, last_src = o, s; return o, s end
        sleep(0.02)
    end
    return last_out, last_src
end
-- read the three battery percentages (nil for any that don't read)
local function readBatteries()
    local b = {}
    for i, ln in ipairs(BATT_LINES) do b[i] = parseLine(ln) end
    return b
end
local function median(t)
    local c = {}
    for i = 1, #t do c[i] = t[i] end
    table.sort(c)
    local n = #c
    if n == 0 then return 0 end
    if n % 2 == 1 then return c[(n+1)/2] else return (c[n/2]+c[n/2+1])/2 end
end
local function readRatioOnce()
    local rs = {}
    for i = 1, READ_TRIES do
        local o, s = readPair()
        rs[#rs+1] = (s > 1) and (o / s) or 0
        if i < READ_TRIES then sleep(0.02) end
    end
    return median(rs)
end
local function readAvg()
    local sum = 0
    for i = 1, AVG_N do sum = sum + readRatioOnce(); if i < AVG_N then sleep(0.02) end end
    return sum / AVG_N
end
-- a quick settled-enough read for probing: one short settle then one average.
-- much faster than readSteady's poll-until-stable loop, accurate enough when
-- we already expect a clear move.
local PROBE_SETTLE = 0.30
local function readQuick()
    sleep(PROBE_SETTLE)
    return readAvg()
end
local function readSteady()
    sleep(SETTLE_MIN)
    local prev, steady, t = readAvg(), 0, SETTLE_MIN
    while t < SETTLE_MAX do
        sleep(SETTLE_POLL); t = t + SETTLE_POLL
        local v = readAvg()
        if math.abs(v - prev) < noise then
            steady = steady + 1
            if steady >= STEADY_N then return v end
        else steady = 0 end
        prev = v
    end
    return prev
end

-- debug log
local DEBUG       = true
local DEBUG_FILE  = "calibrate.log"
local dbgHandle   = nil
local dbgT0       = os.clock()
local function dbg(fmt, ...)
    if not DEBUG then return end
    local msg = select('#', ...) > 0 and string.format(fmt, ...) or fmt
    local line = string.format("[%7.2fs] %s", os.clock() - dbgT0, msg)
    print(line)
    if dbgHandle then dbgHandle.writeLine(line); dbgHandle.flush() end
end
local function dbgOpen()
    dbgT0 = os.clock()
    if DEBUG then dbgHandle = fs.open(DEBUG_FILE, "w") end
    dbg("=== calibration debug log ===")
end
local function dbgClose()
    if dbgHandle then dbg("=== end ==="); dbgHandle.close(); dbgHandle = nil end
end

-- zero signal
-- magenta on whenever output is at/below ZERO_V (hook for battery backup)
local function updateZeroSignal(out_v)
    setChan(COL_ZERO, out_v <= ZERO_V)
end

-- homing / nav
local function driveToLimit(wantUp, label)
    local side = wantUp and dir_up or dir_down
    local want = wantUp and 1 or -1
    local sig  = math.max(noise * 3, 0.01)
    local moved, stalls, swaps, bursts = false, 0, 0, 0
    local wrong, flat, SWAP_AFTER = 0, 0, 3
    setSpeed(ROUGH_RPM)
    while bursts < MAX_BURSTS do
        bursts = bursts + 1
        local before = readSteady()
        for _ = 1, BURST do pulse(side, PULSE_DUR) end
        local after = readSteady()
        local net   = (after - before) * want
        S.status = label .. string.format(" r=%.3f", after)
        if net > sig then moved, stalls, wrong, flat = true, 0, 0, 0
        elseif net < -sig then
            wrong = wrong + 1; flat = 0
            if wrong >= SWAP_AFTER then
                dir_up, dir_down = dir_down, dir_up
                side = wantUp and dir_up or dir_down
                swaps = swaps + 1; wrong = 0; moved = false
                if swaps > 3 then break end
            end
        else
            if moved then
                stalls = stalls + 1
                if stalls >= STALL_BURSTS then break end
            else
                flat = flat + 1
                if flat >= SWAP_AFTER then
                    dir_up, dir_down = dir_down, dir_up
                    side = wantUp and dir_up or dir_down
                    swaps = swaps + 1; flat = 0
                    if swaps > 3 then break end
                end
            end
        end
    end
    clutchOff()
    return readSteady()
end

local function gotoRatio(tr, rmin, rmax, navRpm)
    navRpm = navRpm or ROUGH_RPM
    setSpeed(navRpm)
    local span    = math.max(0.01, rmax - rmin)
    local v       = readSteady()
    local stepEst = 0
    local tol     = math.max(noise * 3, span * 0.03)
    local bestErr = math.abs(v - tr)
    local noProg  = 0
    for _ = 1, MAX_BURSTS do
        local err = tr - v
        if math.abs(err) <= tol then break end
        local side = (err > 0) and dir_up or dir_down
        local dur  = NAV_DUR_MIN
        if stepEst > 0 then
            dur = NAV_DUR_MIN * (math.abs(err) * 0.7 / stepEst)
            if dur < NAV_DUR_MIN then dur = NAV_DUR_MIN
            elseif dur > NAV_DUR_MAX then dur = NAV_DUR_MAX end
        end
        local before = v
        pulse(side, dur)
        v = readSteady()
        local moved = math.abs(v - before)
        if moved > noise then
            stepEst = moved * (NAV_DUR_MIN / dur)
            tol     = math.max(noise * 3, (moved / dur) * NAV_DUR_MIN * 0.6)
        end
        local err2 = math.abs(v - tr)
        if err2 < bestErr - noise then bestErr = err2; noProg = 0
        else noProg = noProg + 1; if noProg >= 4 then break end end
    end
    clutchOff()
    return v
end

-- calibration
local function measureNoise()
    local s = {}
    for _ = 1, 12 do s[#s + 1] = readAvg(); sleep(0.05) end
    local sum = 0; for _, x in ipairs(s) do sum = sum + x end
    local mean = sum / #s
    local var = 0; for _, x in ipairs(s) do var = var + (x - mean)^2 end
    noise = math.max(math.sqrt(var / #s) * 2, 0.0005)
    RNOISE = noise
end

local function measureDur(d, rmid, rmin, rmax, rpm)
    local span = math.max(0.01, rmax - rmin)
    local samples = {}
    local t0 = os.clock()
    for rep = 1, REPEATS do
        setSpeed(rpm)
        local start = readQuick()
        local useUp = (start < rmid)
        local side  = useUp and dir_up or dir_down
        pulse(side, d)
        local fin = readQuick()
        local dr = math.abs(fin - start)
        samples[#samples + 1] = dr
        dbg("    rep %d: %s d=%.3f  r %.4f->%.4f  dr=%.4f",
            rep, useUp and "UP" or "DN", d, start, fin, dr)
        if fin > rmax - span*0.05 or fin < rmin + span*0.05 then
            dbg("    near edge (r=%.4f), recentering to %.4f", fin, rmid)
            gotoRatio(rmid, rmin, rmax)
        end
    end
    local m = median(samples)
    dbg("  d=%.3f -> dr=%.4f (median of %d, %.1fs)", d, m, REPEATS, os.clock() - t0)
    return m
end

local function fitLinear(data)
    local n, sx, sy, sxx, sxy = #data, 0, 0, 0, 0
    for _, p in ipairs(data) do
        sx = sx + p.d; sy = sy + p.dr; sxx = sxx + p.d*p.d; sxy = sxy + p.d*p.dr
    end
    local denom = (n*sxx - sx*sx)
    local k = (denom ~= 0) and (n*sxy - sx*sy)/denom or (sy/sx)
    local c = (sy - k*sx) / n
    if k <= 0 then k = sy / sx; c = 0 end
    local d0 = (k > 0) and math.max(0, -c/k) or 0
    return k, d0
end

-- Full calibration. Sets RMIN/RMAX/RNOISE/SPD and writes the profile file.
local function runCalibration()
    S.calibrating = true
    dbgOpen()
    local tStart = os.clock()
    S.status = "calibrating: noise"
    out_mask = 0; applyMask()
    setRelay(false)                      -- output relay OPEN during calibration
    sleep(0.3)
    local tn = os.clock()
    measureNoise()
    dbg("noise = %.5f  (%.1fs)", noise, os.clock() - tn)

    S.status = "calibrating: homing"
    setSpeed(ROUGH_RPM)
    local th = os.clock()
    dbg("homing down @ %d RPM...", ROUGH_RPM)
    local rmin = driveToLimit(false, "home")
    dbg("home rmin=%.4f (%.1fs)", rmin, os.clock() - th)
    th = os.clock()
    dbg("sweeping up @ %d RPM...", ROUGH_RPM)
    local rmax = driveToLimit(true,  "sweep")
    dbg("sweep rmax=%.4f (%.1fs)", rmax, os.clock() - th)
    local rspan = math.max(0.01, rmax - rmin)
    local rmid  = rmin + 0.5 * rspan
    dbg("range: rmin=%.4f rmax=%.4f span=%.4f mid=%.4f", rmin, rmax, rspan, rmid)
    if rspan < 0.02 then
        dbg("FAIL: range tiny"); S.status = "CAL FAIL: range tiny"
        S.calibrating = false; dbgClose(); return false
    end

    local floor = noise * 1.5
    dbg("move threshold (floor) = %.5f", floor)
    local models = {}
    for _, rpm in ipairs(SPEEDS) do
        local tsp = os.clock()
        S.status = string.format("cal %d RPM", rpm)
        dbg("--- speed %d RPM ---", rpm)
        gotoRatio(rmid, rmin, rmax)
        local data, dmin, dfail = {}, nil, nil
        for _, d in ipairs(PROBE_DURS) do
            local dr = measureDur(d, rmid, rmin, rmax, rpm)
            local ok = dr > floor
            S.status = string.format("cal %dRPM d=%.3f dr=%.4f %s",
                                     rpm, d, dr, ok and "move" or "floor")
            if ok and not dfail then data[#data+1] = {d=d, dr=dr}; dmin = d
            elseif not ok and not dfail then
                dfail = d
                dbg("  floor reached at d=%.3f; stopping probes for this speed", d)
                break        -- once below floor, shorter pulses won't move either
            end
        end
        if #data >= 2 then
            local k, d0 = fitLinear(data)
            models[rpm] = { k = k, d0 = d0, dmin = dmin or PROBE_DURS[#PROBE_DURS] }
            dbg("speed %d RPM: k=%.5f d0=%.4f dmin=%.4f  (%d pts, %.1fs)",
                rpm, k, d0, models[rpm].dmin, #data, os.clock() - tsp)
        else
            dbg("speed %d RPM: too few moving points (%d) - skipped (%.1fs)",
                rpm, #data, os.clock() - tsp)
        end
    end
    clutchOff()
    if not next(models) then
        dbg("FAIL: no speeds characterized"); S.status = "CAL FAIL: no speeds"
        S.calibrating = false; dbgClose(); return false
    end

    RMIN, RMAX, RNOISE, SPD = rmin, rmax, noise, models
    dbg("calibration done in %.1fs (%.1f min)",
        os.clock() - tStart, (os.clock() - tStart) / 60)

    -- write profile
    local f = fs.open(PROFILE_FILE, "w")
    if f then
        f.writeLine("-- variac profile (ratio space, per-speed linear models)")
        f.writeLine("return {")
        f.writeLine(string.format("  rmin = %.5f,", rmin))
        f.writeLine(string.format("  rmax = %.5f,", rmax))
        f.writeLine(string.format("  raise = %q,", dir_up == COL_UP and "yellow" or "brown"))
        f.writeLine(string.format("  noise = %.5f,", noise))
        f.writeLine("  speeds = {")
        for _, rpm in ipairs(SPEEDS) do
            local m = models[rpm]
            if m then f.writeLine(string.format(
                "    [%d] = { k = %.6f, d0 = %.5f, dmin = %.5f },", rpm, m.k, m.d0, m.dmin)) end
        end
        f.writeLine("  },")
        f.writeLine("}")
        f.close()
        dbg("profile written to %s", PROFILE_FILE)
    end
    S.status = "calibrated"
    S.calibrating = false
    dbgClose()
    return true
end

local function saveTarget()
    local f = fs.open(TARGET_FILE, "w")
    if f then f.writeLine(tostring(math.floor(S.target_v + 0.5))); f.close() end
end
local function loadTarget()
    if not fs.exists(TARGET_FILE) then return end
    local f = fs.open(TARGET_FILE, "r")
    if f then
        local v = tonumber(f.readLine() or "")
        f.close()
        if v then S.target_v = v end
    end
end

local function loadProfile()
    if not fs.exists(PROFILE_FILE) then return false end
    local ok, prof = pcall(dofile, PROFILE_FILE)
    if not ok or not prof or not prof.speeds or not prof.rmin then return false end
    RMIN, RMAX = prof.rmin, prof.rmax
    RNOISE = prof.noise or 0.005
    noise  = RNOISE
    SPD    = prof.speeds
    if prof.raise == "brown" then dir_up, dir_down = COL_DOWN, COL_UP end
    return true
end

-- speed pick
local function model(rpm) return SPD[rpm] end
-- Dead band is the target TOLERANCE (sub-0.5V). We don't widen it to the gear's
-- min step anymore; instead, sub-dmin trim pulses provide the fine resolution
-- needed to actually reach this band.
local function effDeadband(s)
    return DEADBAND_V
end
local function pickSpeed(abs_v)
    local want
    if abs_v > SPD16_ABOVE then want = 16
    elseif abs_v > SPD8_ABOVE then want = 8
    else want = 4 end
    if model(want) then return want end
    for _, r in ipairs({4, 8, 16}) do if model(r) then return r end end
    return 4
end

-- tui / drawing
local buttons = {}
local function addButton(x1,y1,x2,y2,id) buttons[#buttons+1] = {x1,y1,x2,y2,id} end
local function hitTest(x,y)
    for _, b in ipairs(buttons) do
        if x>=b[1] and x<=b[3] and y>=b[2] and y<=b[4] then return b[5] end
    end
end

-- map a color to its blit hex char. Use CC's colors.toBlit when available;
-- fall back safely so an unexpected color can never nil-crash a blit.
local function blitChar(c)
    if colors.toBlit then
        local ok, ch = pcall(colors.toBlit, c)
        if ok and ch then return ch end
    end
    -- fallback: log2 of the color value -> hex digit
    local map = { [1]="0",[2]="1",[4]="2",[8]="3",[16]="4",[32]="5",[64]="6",
                  [128]="7",[256]="8",[512]="9",[1024]="a",[2048]="b",
                  [4096]="c",[8192]="d",[16384]="e",[32768]="f" }
    return map[c] or "0"
end
local function blitLine(x, y, text, fg, bg)
    local w = monitor.getSize()
    if x < 1 then x = 1 end
    text = text:sub(1, w - x + 1)
    if #text == 0 then return end
    monitor.setCursorPos(x, y)
    monitor.blit(text, blitChar(fg):rep(#text), blitChar(bg):rep(#text))
end
local function fill(x, y, n, bg)
    if n <= 0 then return end
    monitor.setCursorPos(x, y)
    monitor.blit((" "):rep(n), blitChar(colors.white):rep(n), blitChar(bg):rep(n))
end
local function clearRow(y)
    local w = monitor.getSize(); fill(1, y, w, colors.black)
end

local function drawGraph(gx1, gy1, gx2, gy2)
    local gw = gx2 - gx1 + 1
    local gh = gy2 - gy1 + 1
    for y = gy1, gy2 do fill(gx1, y, gw, colors.black) end
    local data = getHist(gw)
    if #data < 2 then blitLine(gx1, gy1, "collecting...", colors.gray, colors.black); return end
    local lo, hi = S.target_v, S.target_v
    for _, v in ipairs(data) do if v < lo then lo = v end; if v > hi then hi = v end end
    if hi - lo < 5 then local m=(hi+lo)/2; lo=m-3; hi=m+3 end
    local pad = (hi - lo) * 0.1; lo = lo - pad; hi = hi + pad
    local function rowOf(v)
        local f = (v - lo) / (hi - lo)
        local r = gy2 - math.floor(f * (gh - 1) + 0.5)
        if r < gy1 then r = gy1 elseif r > gy2 then r = gy2 end
        return r
    end
    local tr = rowOf(S.target_v)
    for x = gx1, gx2 do blitLine(x, tr, "-", colors.gray, colors.black) end
    local x0 = gx2 - #data + 1
    for i, v in ipairs(data) do
        local onT = math.abs(v - S.target_v) <= DEADBAND_V
        blitLine(x0 + (i-1), rowOf(v), "*", onT and colors.lime or colors.orange, colors.black)
    end
    blitLine(gx1, gy1, string.format("%d", math.floor(hi)), colors.gray, colors.black)
    blitLine(gx1, gy2, string.format("%d", math.floor(lo)), colors.gray, colors.black)
end

-- draw a sized button: filled box with a centered label, registers hit region
local function button(x1, y1, x2, y2, id, text, bg, fg)
    fg = fg or colors.white
    for yy = y1, y2 do fill(x1, yy, x2 - x1 + 1, bg) end
    local cy = math.floor((y1 + y2) / 2)
    local cx = x1 + math.floor((x2 - x1 + 1 - #text) / 2)
    blitLine(cx, cy, text, fg, bg)
    addButton(x1, y1, x2, y2, id)
end

-- lay out N buttons evenly across [x1..x2] with a 1-col gap, each `h` rows tall
local function buttonRow(x1, x2, ytop, h, defs)
    local n = #defs
    local gap = 1
    local total = x2 - x1 + 1
    local bw = math.floor((total - gap * (n - 1)) / n)
    local x = x1
    for i, d in ipairs(defs) do
        local bx2 = (i == n) and x2 or (x + bw - 1)
        button(x, ytop, bx2, ytop + h - 1, d.id, d.text, d.bg, d.fg)
        x = bx2 + 1 + gap
    end
end

local function draw()
    buttons = {}
    local W, H = monitor.getSize()

    -- layout: a full-height vertical separator splits the screen.
    -- left of it: readouts, graph, buttons. right of it: battery panel.
    local nB        = #BATT_LINES
    local TOWER_W   = 5
    local TOWER_GAP = 2
    local panelW    = nB * TOWER_W + (nB - 1) * TOWER_GAP + 1      -- battery panel width
    local sepX      = W - panelW - 1                              -- separator column
    local panelX    = sepX + 2                                    -- batteries start here
    local LW        = sepX - 1                                    -- usable left width

    if sepX < 14 then
        -- screen too narrow for a side panel: fall back to no divider
        sepX = W + 1; LW = W; panelX = W + 1
    end

    -- full-height separator
    if sepX <= W then
        for y = 1, H do blitLine(sepX, y, "|", colors.gray, colors.black) end
    end

    local function clearL(y)               -- clear only the left region of a row
        fill(1, y, LW, colors.black)
    end

    -- ---- left panel: header / readouts ----
    blitLine(1, 1, "VARIAC CONTROLLER", colors.cyan, colors.black)
    clearL(3); blitLine(1, 3, string.format("Out %6.1fV  Src %6.1fV", S.out_v, S.src_v),
                        colors.white, colors.black)
    clearL(4)
    blitLine(1, 4, string.format("Target %6.1fV", S.target_v), colors.yellow, colors.black)
    if LW >= 26 then
        blitLine(18, 4, S.locked and "LOCKED" or "OPEN",
                 S.locked and colors.red or colors.lime, colors.black)
    end
    local err = S.out_v - S.target_v
    clearL(5); blitLine(1, 5, string.format("Error %+6.1fV", err),
                        (math.abs(err)<=DEADBAND_V) and colors.lime or colors.orange, colors.black)
    clearL(6); blitLine(1, 6, "Speed "..(S.speed>0 and (S.speed.." RPM") or "hold")
                        .."  Relay "..(S.relay and "CLOSED" or "open"),
                        S.relay and colors.lime or colors.lightGray, colors.black)
    clearL(7); blitLine(1, 7, "Home: "..(S.homeInfo or "-"), colors.lightGray, colors.black)
    clearL(8); blitLine(1, 8, (S.status or ""), colors.lightGray, colors.black)

    -- ---- button geometry: two rows at the bottom (left panel only) ----
    local BTN_H = math.max(2, math.floor(H / 8))
    local r2top = H - BTN_H + 1
    local r1top = r2top - BTN_H - 1

    -- ---- graph fills the left panel above the buttons ----
    local gTop = 10
    local gBot = r1top - 2
    if gBot >= gTop + 1 and LW >= 12 then drawGraph(2, gTop, LW, gBot) end

    -- ---- right panel: battery banks (full height) ----
    if panelX <= W then
        local SEGS = 10
        -- title
        blitLine(panelX, 1, "BATT", colors.cyan, colors.black)
        -- towers occupy most of the height; reserve top rows for nothing, bottom
        -- rows for the bank number + percentage label
        local towerTop = 3
        local towerBot = H - 2
        local th = towerBot - towerTop + 1
        if th >= 1 then
            local tx = panelX
            for i = 1, nB do
                local p = S.batt[i]
                local lit = p and math.floor((p / 100) * SEGS + 0.5) or 0
                for seg = 1, SEGS do
                    local frac = (seg - 0.5) / SEGS
                    local row = towerBot - math.floor(frac * (th - 1) + 0.5)
                    local on = (seg <= lit)
                    local segCol
                    if not p then segCol = colors.gray
                    elseif not on then segCol = colors.gray
                    elseif p >= 60 then segCol = colors.lime
                    elseif p >= 25 then segCol = colors.orange
                    else segCol = colors.red end
                    fill(tx, row, TOWER_W, on and segCol or colors.black)
                    if not on then
                        blitLine(tx + math.floor(TOWER_W/2), row, ".", colors.gray, colors.black)
                    end
                end
                -- labels under each tower: bank number, then percentage
                blitLine(tx, H - 1, tostring(i), colors.white, colors.black)
                local pct = p and string.format("%d", math.floor(p + 0.5)) or "--"
                blitLine(tx, H, pct, colors.lightGray, colors.black)
                tx = tx + TOWER_W + TOWER_GAP
            end
        end
    end

    -- ---- row 1: target adjust  LOCK / -5 / -1 / +1 / +5 (left panel) ----
    local lockBg = S.locked and colors.red or colors.green
    local minusBg = S.locked and colors.gray or colors.red
    local plusBg  = S.locked and colors.gray or colors.green
    buttonRow(1, LW, r1top, BTN_H, {
        { id = "lock",   text = S.locked and "LOCKED" or "OPEN", bg = lockBg },
        { id = "minus",  text = "-" .. TARGET_STEP,             bg = minusBg },
        { id = "fminus", text = "-" .. TARGET_FINE,             bg = minusBg },
        { id = "fplus",  text = "+" .. TARGET_FINE,             bg = plusBg },
        { id = "plus",   text = "+" .. TARGET_STEP,             bg = plusBg },
    })

    -- ---- row 2: controls  RUN / RELAY / CAL (left panel) ----
    local runBg = S.running and colors.green or colors.gray
    local relBg = S.calibrating and colors.gray
                  or (S.relay and colors.lime or colors.blue)
    local relTxt = S.relay and "RELAY ON" or "RELAY"
    local calBg = S.calibrating and colors.orange or colors.purple
    buttonRow(1, LW, r2top, BTN_H, {
        { id = "run",   text = S.running and "RUNNING" or "PAUSED", bg = runBg },
        { id = "relay", text = relTxt,                               bg = relBg },
        { id = "cal",   text = S.calibrating and "CAL.." or "CAL",   bg = calBg },
    })
end

-- control cycle
local function controlStep()
    local o, s = readPair()
    S.out_v, S.src_v = o, s
    updateZeroSignal(o)
    if s <= 1 then S.status = "no source!"; return 999 end

    S.ratio  = o / s
    S.tratio = S.target_v / s
    local tr = S.tratio
    if tr < RMIN then tr = RMIN elseif tr > RMAX then tr = RMAX end
    local err_r = tr - S.ratio
    local abs_v = math.abs(S.out_v - S.target_v)
    local DB = effDeadband(s)        -- live, never smaller than half a fine step

    -- ---- frozen (settled on least-error position) ----
    if S.frozen then
        clutchOff()
        -- Wake whenever the error exceeds WAKE_V (~0.4V). Settling aims tighter
        -- (DEADBAND_V below it) so there's a hysteresis gap that prevents
        -- wake/settle chatter at the boundary while keeping reaction tight.
        local wake = WAKE_V
        if abs_v > wake then
            S.frozen = false
            S.dirHist = {}
            S.pulse_log = string.format("re-engage (err %.2fV)", abs_v)
        else
            S.pulse_log = string.format("frozen @best (err %.2fV)", abs_v)
            S.good = math.min(S.good + 1, STABLE_HITS); S.bad = 0
            if not S.relayManual and not S.relay and S.good >= STABLE_HITS then setRelay(true) end
            S.status = "controlling " .. S.pulse_log
            return abs_v
        end
    end

    if abs_v <= DB then
        clutchOff()
        S.pulse_log = "hold (on target)"
        S.dirHist = {}                      -- on target: clear oscillation memory
    else
        local rpm = pickSpeed(abs_v)
        local m   = model(rpm)
        local minStepV = (m.dmin * m.k) * s
        -- near target, drop to the finest gear
        if minStepV > abs_v then
            local fm = model(FINE_RPM)
            if fm and rpm ~= FINE_RPM then
                rpm, m = FINE_RPM, fm
                minStepV = (m.dmin * m.k) * s
            end
        end

        local overshootErr = math.abs(minStepV - abs_v)
        if overshootErr >= abs_v and rpm == FINE_RPM then
            -- A normal min-step pulse can't improve things (would overshoot
            -- worse). But we still want sub-0.5V: creep with sub-dmin TRIM
            -- pulses, which move a tiny, sometimes-zero amount. Keep the best.
            local dir  = (err_r > 0) and 1 or -1
            local side = (err_r > 0) and dir_up or dir_down
            setSpeed(FINE_RPM)
            local bestErr, bestRatio = abs_v, S.ratio
            for _ = 1, TRIM_TRIES do
                pulse(side, TRIM_DUR)
                clutchOff()
                local ot, st = readPair()
                local et = math.abs(ot - S.target_v)
                if et < bestErr then bestErr = et; bestRatio = (st>1) and ot/st or bestRatio end
                if et <= DEADBAND_V then break end          -- reached tolerance
                -- if we overshot to the other side, flip direction for next trim
                local newErrSigned = (S.target_v - ot)
                local newDir = (newErrSigned > 0) and 1 or -1
                if newDir ~= dir then
                    dir = newDir
                    side = (dir > 0) and dir_up or dir_down
                end
            end
            -- settle on the best position we found, then freeze
            if bestErr > DEADBAND_V then
                gotoRatio(bestRatio, RMIN, RMAX, FINE_RPM); clutchOff()
            end
            local ofb, sfb = readPair()
            S.frozen = true
            S.frozenErr = math.abs(ofb - S.target_v)
            S.dirHist = {}
            S.pulse_log = string.format("trimmed -> %.2fV", S.frozenErr)
        elseif overshootErr >= abs_v then
            -- not on fine gear yet but a step overshoots: just hold this cycle,
            -- next cycle pickSpeed/min-step logic will drop to fine
            clutchOff()
            S.pulse_log = string.format("hold (min %.1fV, err %.1fV)", minStepV, abs_v)
        else
            local dir  = (err_r > 0) and 1 or -1
            local side = (err_r > 0) and dir_up or dir_down
            setSpeed(rpm)
            local dur = math.abs(err_r) / m.k + m.d0
            local exactDur = (math.abs(err_r) / m.k) + m.d0
            if dur > exactDur then dur = exactDur end
            if dur < m.dmin then dur = m.dmin elseif dur > NAV_DUR_MAX then dur = NAV_DUR_MAX end
            pulse(side, dur)
            clutchOff()
            S.pulse_log = string.format("%s %.3fs @%dRPM", (dir>0) and "UP" or "DN", dur, rpm)

            local o2, s2 = readPair()
            local rNow = (s2 > 1) and (o2 / s2) or S.ratio
            local errNow = math.abs(o2 - S.target_v)
            S.dirHist[#S.dirHist + 1] = { dir = dir, err = errNow, ratio = rNow }
            while #S.dirHist > OSC_WINDOW do table.remove(S.dirHist, 1) end

            if #S.dirHist >= OSC_WINDOW then
                local minErr = math.huge
                local best = S.dirHist[1]
                for _, e in ipairs(S.dirHist) do
                    if e.err < minErr then minErr = e.err end
                    if e.err < best.err then best = e end
                end
                local noProgress = (S.dirHist[#S.dirHist].err >= S.dirHist[1].err - DB)
                local cantSettle = (minErr > DB)
                if noProgress and cantSettle then
                    S.status = "settling on best position..."
                    gotoRatio(best.ratio, RMIN, RMAX, FINE_RPM)
                    clutchOff()
                    local ofb, sfb = readPair()
                    S.frozen = true
                    S.frozenErr = math.abs(ofb - S.target_v)
                    S.dirHist = {}
                    S.pulse_log = string.format("settled %.2fV", S.frozenErr)
                end
            end
        end
    end

    -- relay: automatic hysteresis, unless the user has taken manual control
    if not S.relayManual then
        local GOOD_V = DB * 1.5
        if abs_v <= GOOD_V then S.good = math.min(S.good + 1, STABLE_HITS); S.bad = 0
        else S.bad = S.bad + 1; if S.good > 0 then S.good = S.good - 1 end end
        if S.relay then
            if S.bad >= 3 and abs_v > REOPEN_V then setRelay(false) end
        else
            if S.good >= STABLE_HITS then setRelay(true) end
        end
    end
    S.status = "controlling " .. (S.pulse_log or "")
    return abs_v
end

-- coroutines
local homed = false
local function controlLoop()
    while true do
        if S.calibrating then
            sleep(0.1)
        elseif S.running then
            if not homed then
                S.status = "homing..."; setRelay(false)
                local rb = driveToLimit(false, "home")
                local o, sv = readPair()
                S.homeInfo = string.format("rmin=%.3f  bottom=%.0fV @src %.0f",
                                           rb, (sv>1) and rb*sv or 0, sv)
                homed = true
            end
            controlStep()
            S.batt = readBatteries()
            pushHist(S.out_v)
        else
            local o, s = readPair()
            S.out_v, S.src_v = o, s
            if s > 1 then S.ratio = o / s end
            updateZeroSignal(o)
            S.batt = readBatteries()
            pushHist(S.out_v)
            sleep(0.3)
        end
        sleep(CYCLE_PAUSE)
    end
end

local function changeTarget(delta)
    if S.locked then
        S.status = "target LOCKED - tap UNLOCK first"
        return
    end
    S.target_v = math.max(TARGET_MIN, S.target_v + delta)
    S.frozen = false; S.dirHist = {}
    saveTarget()
    S.status = string.format("target -> %.0fV", S.target_v)
end

local function uiLoop()
    while true do
        draw()
        local _, _, x, y = os.pullEvent("monitor_touch")
        local id = hitTest(x, y)
        if id == "lock" then
            S.locked = not S.locked
        elseif id == "plus" then
            changeTarget(TARGET_STEP)
        elseif id == "minus" then
            changeTarget(-TARGET_STEP)
        elseif id == "fplus" then
            changeTarget(TARGET_FINE)
        elseif id == "fminus" then
            changeTarget(-TARGET_FINE)
        elseif id == "run" then
            if not S.calibrating then
                S.running = not S.running
                if S.running then
                    S.good, S.bad = 0, 0
                    S.relayManual = false        -- fresh run: auto-relay resumes
                else
                    clutchOff(); setRelay(false)
                    S.relayManual = false
                end
            end
        elseif id == "relay" then
            -- manual relay toggle works any time; takes over from auto control
            if not S.calibrating then
                setRelay(not S.relay)
                S.relayManual = true
                S.status = "relay " .. (S.relay and "CLOSED (manual)" or "open (manual)")
            end
        elseif id == "cal" then
            if not S.calibrating and not S.running then
                S.running = false
                homed = false
                -- run calibration in this coroutine; control loop idles on the flag
                runCalibration()
            end
        end
    end
end

local function drawTimer() while true do draw(); sleep(0.4) end end

-- main
out_mask = 0; applyMask()
clutchOff(); setRelay(false)
setChan(COL_ZERO, false)
monitor.setBackgroundColor(colors.black); monitor.clear()

loadTarget()                 -- restore persisted target (default 240 if none)

-- load profile, or auto-calibrate if none
if loadProfile() then
    S.status = "profile loaded"
else
    S.status = "no profile - calibrating"
    draw()
    runCalibration()
end

-- clamp default target into achievable band at current source
do
    local o, s = readPair()
    if s and s > 1 then
        local lo, hi = RMIN*s, RMAX*s
        if S.target_v < lo then S.target_v = math.floor(lo+0.5) end
        if S.target_v > hi then S.target_v = math.floor(hi-0.5) end
    end
end

parallel.waitForAny(controlLoop, uiLoop, drawTimer)