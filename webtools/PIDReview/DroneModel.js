// The mathematical model behind PID Review's model panel. No page code here, so it also runs in Node.
//   turn rate / output = A (1 + z s) e^(-d s) / (s (Tm s + 1)), seen through the gyro filter
//  measure():  A, Tm and d from the logged output and turn rate
//  design():   gains worked out from A, Tm and d
//  margins():  how far a set of gains is from oscillating
//  command(), gust(): the closed loop in time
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
        // z: yaw's kick from spinning the props up, 0 for roll and pitch
        let G = mul([p.A, p.A * (p.z || 0) * w], [Math.cos(w * p.d), -Math.sin(w * p.d)])
        G = div(G, mul([0, w], [1, w * p.Tm]))
        return div(mul(G, [wg * wg, 0]), [wg * wg - w * w, Math.SQRT2 * wg * w])
    }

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
            const before = motor
            motor += (late - motor) * a
            this.w += p.A * (motor * DT + (p.z || 0) * (motor - before))
            v += (wg * wg * (this.w - this.y) - Math.SQRT2 * wg * v) * DT
            this.y += v * DT
        }
    }

    // Rate controller as in AC_PID, with target, error and D filters
    function Controller(g) {
        let tf = 0, ef = 0, df = 0, I = 0
        return (target, y) => {
            tf += (target - tf) * alpha(g.fltt)
            const before = ef
            ef += ((tf - y) - ef) * alpha(g.flte)
            df += ((ef - before) / DT - df) * alpha(g.fltd)
            I = clamp(I + ef * g.I * DT, -0.5, 0.5)
            return clamp(ef * g.P + I + df * g.D + tf * g.ff, -1, 1)
        }
    }

    function sqrt_controller(e, p, amax) {
        const linear = amax / (p * p)
        return e > linear ? Math.sqrt(2 * amax * (e - linear / 2)) : e < -linear ? -Math.sqrt(2 * amax * (-e - linear / 2)) : e * p
    }

    // Commanded angle (deg) at t = 0, shaped as ArduPilot shapes it. shape: { accel (deg/s/s), rate_max (deg/s), tc }
    function command(p, g, shape, angle_deg, seconds) {
        const m = new Plant(p), control = Controller(g), amax = shape.accel * D2R, goal = angle_deg * D2R
        const angle = [], wanted = []
        let now = 0, desired = 0, desired_rate = 0, over = 0, reached = null
        for (let k = 0; k < seconds * FS; k++) {
            let rate = sqrt_controller(goal - desired, 1 / shape.tc, amax)
            if (shape.rate_max > 0) { rate = clamp(rate, -shape.rate_max * D2R, shape.rate_max * D2R) }
            desired_rate += clamp(rate - desired_rate, -amax * DT, amax * DT)
            desired += desired_rate * DT
            m.step(control(desired_rate + g.ang * (desired - now), m.y))
            now += m.w * DT
            angle.push(now * R2D)
            wanted.push(desired * R2D)
            over = Math.max(over, now / goal - 1)
            if (reached === null && now >= 0.9 * goal) { reached = k / FS }
        }
        return { angle, wanted, overshoot: over * 100, reached }
    }

    // A knock that suddenly turns the drone at rate_deg. Back: the last time it is further than 10% of the peak
    function gust(p, g, rate_deg, seconds) {
        const m = new Plant(p), control = Controller(g), angle = []
        m.w = rate_deg * D2R
        let now = 0
        for (let k = 0; k < seconds * FS; k++) {
            m.step(control(-g.ang * now, m.y))
            now += m.w * DT
            angle.push(now * R2D)
        }
        const peak = Math.max(...angle.map(Math.abs))
        const last = angle.findLastIndex(a => Math.abs(a) > 0.1 * peak)
        return { angle, peak, back: last === angle.length - 1 ? null : last / FS }
    }

    // The gains that use the drone's speed without using up its reserve.
    // Everything late in the loop adds up to one delay; the loop may cross over at 1 / (2 x delay).
    const SAFETY = 0.85
    function design(p, yaw, g) {
        const gyro_delay = Math.SQRT2 / (TAU * p.gyro)
        const filter_delay = yaw && g.flte > 0 ? 1 / (TAU * g.flte) : 0
        // Roll and pitch: D cancels the motor lag. Yaw has no D, so the motor lag stays in the delay
        const delay = p.d + gyro_delay + (yaw ? p.Tm + filter_delay : 0)
        const speed = (yaw ? 1 : SAFETY) / (2 * delay)
        const P = speed / p.A
        return {
            gyro_delay, filter_delay, delay, speed, safety: yaw ? 1 : SAFETY,
            gains: { ...g, P, I: yaw ? P / 10 : P, D: yaw ? 0 : P * p.Tm, ang: speed / (yaw ? 2 : 4) }
        }
    }

    // The logged turn rate beside what the model makes of the logged output, busiest stretch, in deg/s.
    // Both without what is slower than 0.5 Hz: that part is wind and trim, which the output cannot show.
    function compare(batches, p, seconds) {
        let best = null
        for (const b of batches) {
            const n = Math.round(seconds * b.rate)
            if (!(b.rate >= 40) || b.act.length < 2 * n) { continue }
            for (let from = Math.round(n / 2); from + n < b.act.length; from += n >> 2) {
                // How much the target moves about, not how large it is: a steady target is not a busy stretch
                let sum = 0, squares = 0
                for (let i = from; i < from + n; i++) { sum += b.tar[i]; squares += b.tar[i] ** 2 }
                const energy = (squares - sum * sum / n) / n
                if (best === null || energy > best.energy) { best = { energy, b, from, n } }
            }
        }
        if (best === null) { return null }
        const { b, from, n } = best
        const start = Math.max(0, from - n), stop = Math.min(b.act.length, from + n + Math.round(n / 2))
        const m = new Plant(p), model = [], real = []
        for (let k = 0; start + k * b.rate / FS < stop - 1; k++) {
            const t = start + k * b.rate / FS, j = Math.floor(t), part = t - j
            m.step(b.out[j] + (b.out[j + 1] - b.out[j]) * part)
            model.push(m.y * R2D)
            real.push(b.act[j] + (b.act[j + 1] - b.act[j]) * part)
        }
        const fast = x => {
            const slow = x.slice(), a = alpha(0.5)
            for (let i = 1; i < slow.length; i++) { slow[i] = slow[i - 1] + (x[i] - slow[i - 1]) * a }
            for (let i = slow.length - 2; i >= 0; i--) { slow[i] = slow[i + 1] + (slow[i] - slow[i + 1]) * a }
            return x.map((v, i) => v - slow[i])
        }
        const cut = x => { const i = Math.round((from - start) / b.rate * FS); return fast(x).slice(i, i + seconds * FS) }
        return { time: b.time[from], real: cut(real), model: cut(model) }
    }

    root.DroneModel = { measure, design, margins, command, gust, compare, FS }
})(typeof window !== "undefined" ? window : globalThis)
