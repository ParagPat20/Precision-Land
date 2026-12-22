// The maths behind the AUTOTUNE panel. No page code here, so it also runs in Node.
//  1. measure():  how strongly and how late the drone answers its motors, from the logged output and turn rate
//  2. margins():  how far a set of gains is from oscillating on that drone
//  3. autotune(): ArduCopter 4.7.3 AUTOTUNE (AC_AutoTune_Multi) flown on that drone, twitch by twitch
// Angles are radians inside, degrees where a name or comment says so.
(function (root) {
    const FS = 400
    const DT = 1 / FS
    const D2R = Math.PI / 180
    const R2D = 180 / Math.PI
    const TAU = 2 * Math.PI

    const clamp = (v, low, high) => v < low ? low : v > high ? high : v
    const mul = (a, b) => [a[0] * b[0] - a[1] * b[1], a[0] * b[1] + a[1] * b[0]]
    const div = (a, b) => {
        const q = b[0] * b[0] + b[1] * b[1]
        return [(a[0] * b[0] + a[1] * b[1]) / q, (a[1] * b[0] - a[0] * b[1]) / q]
    }
    // First order low pass, as in ArduPilot. 0 Hz means off
    const alpha = f => f > 0 ? DT / (DT + 1 / (TAU * f)) : 1

    // Turn rate (rad/s) per unit of output at f Hz: A e^(-ds) / (s (Tm s + 1)), seen through the gyro filter
    function plant_response(p, f) {
        const w = TAU * f
        const wg = TAU * p.gyro
        let G = [p.A * Math.cos(w * p.d), -p.A * Math.sin(w * p.d)]
        G = div(G, mul([0, w], [1, w * p.Tm]))
        return div(mul(G, [wg * wg, 0]), [wg * wg - w * w, Math.SQRT2 * wg * w])
    }

    // ---------------------------------------------------------------- 1. measure
    const FIT_LOW = 0.8    // Hz. Slower is mostly wind and trim
    const FIT_HIGH = 5     // Hz. Faster is mostly vibration

    // batches: [{ rate (Hz), tar, act (deg/s), out (-1 to 1) }]
    // The target drives the comparison: it does not contain the wind, the output and the turn rate both do.
    function measure(batches, gyro) {
        const bins = new Map()
        let windows = 0
        for (const b of batches) {
            if (!(b.rate >= 40)) {
                continue
            }
            // About 5 s per window, thinned to what 5 Hz needs so that long logs stay quick
            const n = Math.round(5.12 * b.rate)
            const cycles = []
            for (let c = Math.ceil(FIT_LOW * n / b.rate); c <= FIT_HIGH * n / b.rate; c++) {
                cycles.push(c)
            }
            const hann = Float64Array.from({ length: n }, (_, i) => 0.5 - 0.5 * Math.cos(TAU * i / n))
            const cos = Float64Array.from({ length: n }, (_, i) => Math.cos(TAU * i / n))
            const sin = Float64Array.from({ length: n }, (_, i) => Math.sin(TAU * i / n))
            const transform = (x, from, c) => {
                let mean = 0
                for (let i = 0; i < n; i++) { mean += x[from + i] }
                mean /= n
                let re = 0, im = 0
                for (let i = 0, k = 0; i < n; i++) {
                    const v = (x[from + i] - mean) * hann[i]
                    re += v * cos[k]
                    im -= v * sin[k]
                    k += c
                    if (k >= n) { k -= n }
                }
                return [re / n, im / n]
            }
            for (let from = 0; from + n <= b.act.length; from += n >> 1) {
                windows++
                for (const c of cycles) {
                    const key = Math.round(c / 5.12 * 1000)
                    const s = bins.get(key) || { f: c * b.rate / n, yr: [0, 0], ur: [0, 0], rr: 0, yy: 0, uu: 0, yu: [0, 0] }
                    bins.set(key, s)
                    const r = transform(b.tar, from, c)
                    const u = transform(b.out, from, c)
                    const y = transform(b.act, from, c).map(v => v * D2R)
                    const add = (sum, a, q) => { sum[0] += a[0] * q[0] + a[1] * q[1]; sum[1] += a[1] * q[0] - a[0] * q[1] }
                    add(s.yr, y, r); add(s.ur, u, r); add(s.yu, y, u)
                    s.rr += r[0] ** 2 + r[1] ** 2
                    s.yy += y[0] ** 2 + y[1] ** 2
                    s.uu += u[0] ** 2 + u[1] ** 2
                }
            }
        }
        const points = []
        for (const s of bins.values()) {
            const cy = (s.yr[0] ** 2 + s.yr[1] ** 2) / (s.yy * s.rr)
            const cu = (s.ur[0] ** 2 + s.ur[1] ** 2) / (s.uu * s.rr)
            const both = Math.min(cy, cu)
            if (both > 0.05 && both < 1) {
                const G = div(s.yr, s.ur)
                points.push({ f: s.f, gain: Math.log(Math.hypot(...G)), phase: Math.atan2(G[1], G[0]), w: both / (1 - both) })
            }
        }
        if (windows < 6 || points.length < 8) {
            return { ok: false, windows }
        }
        let best = { cost: Infinity }
        const total = points.reduce((sum, p) => sum + p.w, 0)
        for (let Tm = 0.015; Tm <= 0.1201; Tm += 0.005) {
            for (let d = 0.002; d <= 0.0501; d += 0.002) {
                const shape = points.map(p => plant_response({ A: 1, Tm, d, gyro }, p.f))
                const lnA = points.reduce((sum, p, i) => sum + p.w * (p.gain - Math.log(Math.hypot(...shape[i]))), 0) / total
                let cost = 0
                points.forEach((p, i) => {
                    const e = p.gain - Math.log(Math.hypot(...shape[i])) - lnA
                    let a = p.phase - Math.atan2(shape[i][1], shape[i][0])
                    a -= TAU * Math.round(a / TAU)
                    cost += p.w * (e * e + a * a)
                })
                if (cost < best.cost) {
                    best = { cost, Tm, d, A: Math.exp(lnA) }
                }
            }
        }
        // Share of the logged turning that this drone, given the logged output, explains
        let left = 0, all = 0
        for (const s of bins.values()) {
            const G = plant_response({ ...best, gyro }, s.f)
            left += s.yy - 2 * (G[0] * s.yu[0] + G[1] * s.yu[1]) + (G[0] ** 2 + G[1] ** 2) * s.uu
            all += s.yy
        }
        return {
            ok: true, windows, A: best.A, Tm: best.Tm, d: best.d, gyro,
            miss: Math.sqrt(best.cost / total / 2), explained: 1 - left / all,
            turning: Math.sqrt(all / windows) * R2D
        }
    }

    // ---------------------------------------------------------------- 2. margins
    // g: { P, I, D, ang, fltt, flte, fltd }. Loop cut at the motors, rate and angle loops together
    function margins(g, p) {
        let pm = 180, gm = 60, before = 0, phase_before = 0, last = null
        for (let i = 0; i < 500; i++) {
            const f = 0.1 * Math.pow(400, i / 499)
            const w = TAU * f
            let C = [g.P, -g.I / w]
            const D = g.fltd > 0 ? div([0, g.D * w], [1, f / g.fltd]) : [0, g.D * w]
            C = [C[0] + D[0], C[1] + D[1]]
            if (g.flte > 0) { C = div(C, [1, f / g.flte]) }
            const outer = div([0, -g.ang / w], [1, g.fltt > 0 ? f / g.fltt : 0])
            const L = mul(mul(plant_response(p, f), C), [1 + outer[0], outer[1]])
            const size = Math.hypot(...L)
            let phase = Math.atan2(L[1], L[0])
            if (last === null) {
                if (phase > 0) { phase -= TAU }
            } else {
                phase += TAU * Math.round((last - phase) / TAU)
            }
            last = phase
            if (i) {
                if (before >= 1 && size < 1) { pm = Math.min(pm, 180 + phase * R2D) }
                if (phase_before >= -Math.PI && phase < -Math.PI && gm === 60) { gm = -20 * Math.log10(size) }
            }
            before = size
            phase_before = phase
        }
        return { pm, gm }
    }

    // ---------------------------------------------------------------- the drone in time
    function Plant(p) {
        const n = Math.max(1, Math.round(p.d * FS))
        const wait = new Float64Array(n)
        const wg = TAU * p.gyro
        const a = DT / (p.Tm + DT)
        let i = 0, motor = 0, v = 0
        this.w = 0    // true turn rate
        this.y = 0    // what the gyro reports
        this.step = u => {
            const late = wait[i]
            wait[i] = u
            i = (i + 1) % n
            motor += (late - motor) * a
            this.w += p.A * motor * DT
            v += (wg * wg * (this.w - this.y) - Math.SQRT2 * wg * v) * DT
            this.y += v * DT
        }
    }

    // Wind of a logged stretch: turning the measured drone does not explain, without its slow drift
    // act in deg/s at any rate, result in rad/s at 400 Hz
    function disturbance(batch, p) {
        const n = Math.floor(batch.act.length / batch.rate * FS)
        const at = (x, k) => {
            const t = k * batch.rate / FS
            const j = Math.min(Math.floor(t), x.length - 2)
            return x[j] + (x[j + 1] - x[j]) * Math.min(1, t - j)
        }
        const m = new Plant(p)
        const V = new Float64Array(n)
        for (let k = 0; k < n; k++) {
            V[k] = at(batch.act, k) * D2R - m.y
            m.step(at(batch.out, k))
        }
        const slow = Float64Array.from(V)
        const a = alpha(0.1)
        for (let i = 1; i < n; i++) { slow[i] = slow[i - 1] + (V[i] - slow[i - 1]) * a }
        for (let i = n - 2; i >= 0; i--) { slow[i] = slow[i + 1] + (slow[i] - slow[i + 1]) * a }
        return V.map((v, i) => v - slow[i])
    }

    // ---------------------------------------------------------------- 3. autotune
    const STAGES = ["Rate D up", "Rate D down", "Rate P up", "Angle P down", "Angle P up"]
    const NEED = 4        // agreeing twitches that end a stage
    const STEP = 0.05     // gain change per twitch, D goes up by twice this
    const MARGIN = 0.2    // the peak must reach 80% of the target for bounce-back to count

    // Rate controller whose gains can change in flight without losing its memory
    function Controller() {
        let tf = 0, ef = 0, df = 0, I = 0
        return (g, ff, target, y) => {
            tf += (target - tf) * alpha(g.fltt)
            const e0 = ef
            ef += ((tf - y) - ef) * alpha(g.flte)
            df += ((ef - e0) / DT - df) * alpha(g.fltd)
            I = clamp(I + ef * g.I * DT, -0.5, 0.5)
            return clamp(ef * g.P + I + df * g.D + tf * ff, -0.6, 0.6)
        }
    }

    function sqrt_controller(e, p, amax) {
        const linear = amax / (p * p)
        return e > linear ? Math.sqrt(2 * amax * (e - linear / 2)) : e < -linear ? -Math.sqrt(2 * amax * (-e - linear / 2)) : e * p
    }

    // start: { P, D, ang, ff, fltt, flte, fltd }
    // craft: { yaw, lean (deg), hover, accel (deg/s/s), rate_max (deg/s), tc, aggr, gmbk, min_d }
    // o:     { wind (rad/s at 400 Hz), from (sample to start in it), keep (record every twitch) }
    function autotune(p, start, craft, o) {
        const yaw = craft.yaw
        const lean_max = craft.lean
        const aggr = clamp(craft.aggr, 0.05, 0.2)
        const gmbk = clamp(craft.gmbk, 0, 0.5)
        // Yaw tunes its error filter in the place of D
        const t = { P: start.P, D: yaw ? start.flte || 2.5 : Math.max(start.D, craft.min_d), sp: start.ang }
        const d_min = yaw ? 1 : craft.min_d
        const d_max = yaw ? 5 : 0.2
        const m = new Plant(p)
        const control = Controller()
        const amax = craft.accel * D2R
        const V = o.wind
        const n = V ? V.length : 0
        const gust = k => {
            if (n < 2) { return 0 }
            const q = (k + (o.from || 0)) % (2 * n - 2)
            return V[q < n ? q : 2 * n - 2 - q]
        }
        const first = gust(0)
        let angle = 0, desired = 0, desired_rate = 0, hold = 0, y = 0, k = 0
        let stage = 0, count = 0, ignore_next = false, scale = 1, dir = 1, why = "", twitches = 0
        const log = []

        const fly = (g, ff, target) => {
            const w = gust(k) - first
            y = m.y + w
            const u = control(g, ff, target, y)
            angle += (m.w + w) * DT
            m.step(u)
            k++
        }
        const level = { ...start, D: yaw ? start.D : Math.max(start.D, 0), I: 0.1 * start.P }

        while (stage < 5 && !why) {
            // Hold level on the starting gains until calm for 250 ms. The limits widen with time
            for (let from = k, calm = k; ;) {
                let wanted = sqrt_controller(hold - desired, 1 / craft.tc, amax)
                if (craft.rate_max > 0) { wanted = clamp(wanted, -craft.rate_max * D2R, craft.rate_max * D2R) }
                desired_rate += clamp(wanted - desired_rate, -amax * DT, amax * DT)
                desired += desired_rate * DT
                fly(level, start.ff, desired_rate + sqrt_controller(desired - angle, start.ang, amax / 2))
                const s = (k - from) / FS
                const wider = Math.min(2, s / 2)
                if (!(Math.abs(angle - hold) < 1.5)) { why = "it loses control on the gains in this log"; break }
                if (s > 6) { why = "it cannot hold level long enough to twitch"; break }
                // ArduPilot checks the turn rate in one direction only (currently_level), so this does too
                if (Math.abs(angle - hold) * R2D > 2.5 * wider || y * R2D > (yaw ? 7.5 : 5) * wider) { calm = k }
                if (k - calm > 0.25 * FS) { break }
            }
            if (why) { break }
            if (k > 25 * 60 * FS) { why = "it is still not finished after 25 minutes"; break }

            // Twitch on the gains being tested, sized so the motors do not saturate
            const by_angle = stage > 2
            const test = yaw ? { ...start, P: t.P, I: 0.01 * t.P, D: 0, flte: t.D, fltt: 0 } : { ...start, P: t.P, I: 0.01 * t.P, D: t.D, fltt: 0 }
            const a = Math.min(alpha(test.flte), alpha(test.fltd))
            const r = 1 - a
            let size = 2 * clamp(craft.hover, 0.1, 0.5) / (r * r * r * a * test.D / DT + test.P)
            if (yaw && craft.rate_max > 0) { size = Math.min(size, craft.rate_max * D2R) }
            const part = yaw ? 0.75 : 1
            const low = yaw ? 15 : 45
            const target_rate = clamp(size * part * R2D, low, Math.max(low, scale * (yaw ? 90 : 180)))
            const target_angle = clamp(size / t.sp * part * R2D, yaw ? lean_max / 6 : lean_max / 3, yaw ? lean_max : lean_max / 2)
            const abort = yaw ? lean_max : lean_max / 2
            const target = by_angle ? target_angle : target_rate
            const top = target * (stage < 2 ? 1 : 1 + 0.5 * aggr)
            const rate0 = y * R2D, angle0 = angle * R2D, filter = alpha(yaw ? 10 : 2 * start.fltd), began = k
            const goal = by_angle ? desired + dir * target_angle * D2R : 0
            let rf = by_angle ? rate0 : 0, rate_max = 0, rate_min = 0, angle_max = 0, angle_min = 0, limit = 2, end = ""
            const trace = o.keep ? [] : null
            while (!end) {
                fly(test, 0, by_angle ? t.sp * (goal - angle) : dir * (target_rate + rate0) * D2R)
                const s = (k - began) / FS
                const lean = dir * (angle * R2D - angle0)
                rf += (dir * (by_angle ? y * R2D : y * R2D - rate0) - rf) * filter
                if (trace) { trace.push(by_angle ? lean : rf) }
                if (by_angle) {
                    if (lean > angle_max) { angle_max = angle_min = lean }
                    if (lean < angle_min && angle_max > top * 0.25) { angle_min = lean }
                    if (rf > rate_max) { rate_max = rate_min = rf }
                    if (rf < rate_min) { rate_min = rf }
                    if (angle_max < top * 0.6321) { limit = Math.min(2, 3 * s) }
                    if (angle_max > top || angle_max - angle_min > angle_max * aggr || s >= limit) { end = "done" }
                } else {
                    if (rf > rate_max) { rate_max = rate_min = rf; angle_min = lean }
                    if (rf < rate_min && rate_max > top * 0.25) { rate_min = rf; angle_min = lean }
                    if (rate_max < top * 0.6321) { limit = Math.min(2, 3 * s) }
                    if (rate_max > top || rate_max - rate_min > rate_max * aggr || s >= limit) { end = "done" }
                    if (lean >= abort) {
                        if (rf === rate_min || angle_min > 0.95 * abort) {
                            end = "abort"
                            if (scale > 0.2) { scale *= 0.9 } else { why = "it reaches the lean limit before a twitch can finish" }
                        } else {
                            end = "done"
                        }
                    }
                }
                if (lean <= -lean_max / 5 || (!yaw && Math.abs(angle) * R2D > lean_max * 2.5 / 3)) { end = "abort" }
            }
            twitches++
            const used = { ...t }
            const flown = stage
            let said = end === "abort" ? "abort" : ""

            // Change the gains by the result
            if (end === "done") {
                const bounce = rate_max - rate_min
                const undo = () => { if (count > 0) { count-- } }
                // A result right after a success is skipped, so one odd twitch cannot undo it
                const trusted = () => { if (!ignore_next) { return true } ignore_next = false; said = "skip"; return false }
                const success = () => { ignore_next = true; count++; said = "agree" }
                if (stage < 2) {
                    if (rate_max > target_rate) {
                        said = "p_down"
                        t.P *= 1 - STEP
                        if (t.P < 0.01) {
                            t.P = 0.01
                            t.D *= 1 - STEP
                            if (t.D <= d_min) { t.D = d_min; count = NEED }
                        }
                    } else if (rate_max < target_rate * (1 - MARGIN) && t.P <= 2) {
                        said = "p_up"
                        t.P = Math.min(2, t.P * (1 + STEP))
                    } else if (stage === 0) {
                        if (bounce > rate_max * aggr) {
                            success()
                        } else if (trusted()) {
                            said = "d_up"
                            undo()
                            t.D *= 1 + 2 * STEP
                            if (t.D >= d_max) { t.D = d_max; count = NEED }
                        }
                    } else if (bounce < rate_max * aggr) {
                        if (trusted()) { count++; said = "agree" }
                    } else {
                        said = "d_down"
                        ignore_next = true
                        undo()
                        t.D *= 1 - STEP
                        if (t.D <= d_min) { t.D = d_min; count = NEED }
                    }
                } else if (stage === 2) {
                    if (rate_max > target_rate * (1 + 0.5 * aggr)) {
                        success()
                    } else if (rate_max < target_rate && rate_max > target_rate * (1 - MARGIN) && bounce > rate_max * aggr && t.D > d_min) {
                        said = "both_down"
                        undo()
                        t.D *= 1 - STEP
                        if (t.D <= d_min) { t.D = d_min; if (!yaw) { why = "rate D falls to its lowest value" } }
                        t.P *= 1 - STEP
                        if (t.P <= 0.01) { why = "rate P falls to its lowest value" }
                    } else if (trusted()) {
                        said = "p_up"
                        undo()
                        t.P *= 1 + STEP
                        if (t.P >= 2) { t.P = 2; count = NEED }
                    }
                } else if (stage === 3) {
                    if (angle_max < target_angle * (1 + 0.5 * aggr)) {
                        if (trusted()) { count++; said = "agree" }
                    } else {
                        said = "sp_down"
                        ignore_next = true
                        undo()
                        t.sp *= 1 - STEP
                        if (t.sp <= 0.5) { why = "angle P falls to its lowest value" }
                    }
                } else if (angle_max > target_angle * (1 + 0.5 * aggr) || (angle_max > target_angle && rate_min < -rate_max * aggr)) {
                    success()
                } else if (trusted()) {
                    said = "sp_up"
                    undo()
                    t.sp *= 1 + STEP
                    if (t.sp >= 40) { t.sp = 40; count = NEED }
                }
            }
            const agreed = count
            if (count >= NEED && !why) {
                count = 0
                scale = 1
                if (stage === 2) {
                    t.P *= 1 - gmbk
                    if (!yaw) { t.D *= 1 - gmbk }
                }
                if (stage === 4) { t.sp *= (1 - gmbk) * (1 - aggr) }
                stage++
            }
            if (o.keep) {
                log.push({
                    stage: flown, by_angle, used, after: { ...t }, said, agreed, target, top, trace, end_stage: stage !== flown,
                    peak: by_angle ? angle_max : rate_max, low: by_angle ? angle_min : rate_min, time: began / FS
                })
            }
            desired = by_angle ? goal : angle
            desired_rate = 0
            dir = -dir
            if (yaw) { hold = angle }    // yaw keeps the new heading, roll and pitch go back to level
        }
        const gains = yaw ? { ...start, P: t.P, I: 0.1 * t.P, ang: t.sp, flte: t.D } : { ...start, P: t.P, I: t.P, D: t.D, ang: t.sp }
        return { ok: !why, why, gains, twitches, time: k / FS, log }
    }

    root.AutotuneModel = { measure, margins, disturbance, autotune, plant_response, STAGES, NEED, FS }
})(typeof window !== "undefined" ? window : globalThis)
