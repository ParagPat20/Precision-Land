// Mathematical model panel of PID Review. The maths is in DroneModel.js. Nothing here writes to the drone.
const model_panel = (() => {
    const AXES = {
        R: { name: "Roll", rate: "ATC_RAT_RLL_", angle: "ATC_ANG_RLL_P", moves: "left and right" },
        P: { name: "Pitch", rate: "ATC_RAT_PIT_", angle: "ATC_ANG_PIT_P", moves: "forward and back" },
        Y: { name: "Yaw", rate: "ATC_RAT_YAW_", angle: "ATC_ANG_YAW_P", moves: "yaw" }
    }
    // This drone, from its flights of 14 December 2026 (8.4 kg, no payload). Used when a log is too calm to measure from
    const KNOWN = {
        R: { A: 87, Tm: 0.045, d: 0.022, z: 0 },
        P: { A: 88, Tm: 0.045, d: 0.020, z: 0 },
        Y: { A: 7, Tm: 0.045, d: 0.022, z: 0.06 }
    }
    const NEEDED = 0.92    // share of the movement a measured drone must explain
    const COLORS = { log: 0, live: 1, model: 2, own: 4 }
    const $ = id => document.getElementById(id)
    let chosen_log = null    // null follows the newest log
    let state = null
    const own = {}           // gains typed in, by axis

    const number = (v, digits) => Number.isFinite(v) ? v.toFixed(digits) : "-"
    const gain = v => v === 0 ? "0" : Math.abs(v) < 0.1 ? v.toFixed(4) : Math.abs(v) < 1 ? v.toFixed(3) : v.toFixed(2)

    function read_gains(axis, value) {
        const of = name => { const v = value(axis.rate + name); return Number.isFinite(v) ? v : 0 }
        return { P: of("P"), I: of("I"), D: of("D"), ff: of("FF"), fltt: of("FLTT"), flte: of("FLTE"), fltd: of("FLTD"), ang: value(axis.angle) }
    }

    // Logged stretches inside the chosen time range
    function read_batches(PID) {
        const from = parseFloat($("TimeStart").value), to = parseFloat($("TimeEnd").value)
        const batches = []
        for (const batch of PID.sets.flat()) {
            if (!batch) { continue }
            let a = 0, b = batch.time.length
            while (a < b && batch.time[a] < from) { a++ }
            while (b > a && batch.time[b - 1] > to) { b-- }
            if (b - a > 1) {
                const cut = x => x.slice(a, b)
                batches.push({ rate: batch.sample_rate, time: cut(batch.time), tar: cut(batch.Tar), act: cut(batch.Act), out: cut(batch.Out) })
            }
        }
        return batches
    }

    function update() {
        if (loaded_logs.length === 0) { return }
        const log_index = chosen_log ?? loaded_logs.length - 1
        const log = loaded_logs[log_index]
        const PID = log[get_axis_index()]
        const letter = PID?.id[1] || PID?.id[0].slice(-1)
        const axis = AXES[letter]
        const value = name => log.all_params.get(name)
        state = null
        // Copter only: other vehicles have different loops
        if (log.build_type === 2 && PID?.have_data && Number.isFinite(value(axis.angle))) {
            const batches = read_batches(PID)
            const gyro = value("INS_GYRO_FILTER") || 20
            const fit = DroneModel.measure(batches, gyro)
            // In calm flights the wind leaks into the measurement and doubles the delay. In 23 logs of this drone
            // the sound results explained 94% or more, the wrong ones 90% or less.
            const sound = fit.ok && fit.explained >= NEEDED && fit.miss <= 0.08
            const yaw = letter === "Y"
            const drone = sound ? { A: fit.A, Tm: fit.Tm, d: fit.d, z: 0, gyro } : { ...KNOWN[letter], gyro }
            state = {
                log_index, letter, axis, batches, fit, sound, yaw, drone, start: { ...drone }, gains: read_gains(axis, value),
                shape: {
                    accel: value(`ATC_ACC_${letter}_MAX`) || value(`ATC_ACCEL_${letter}_MAX`) / 100 || (yaw ? 90 : 720),
                    rate_max: value(`ATC_RATE_${letter}_MAX`) || 0,
                    tc: value("ATC_INPUT_TC") || 0.15
                }
            }
        }
        render()
    }

    function live_gains() {
        const cache = typeof live_param_cache === "undefined" ? null : live_param_cache
        const value = name => cache?.[name]?.value
        const { axis } = state
        return Number.isFinite(value(axis.rate + "P")) && Number.isFinite(value(axis.angle)) ? read_gains(axis, value) : null
    }

    function reserve(exact) {
        // Judge the numbers as shown, so equal numbers get equal words
        const m = { gm: Math.round(exact.gm * 10) / 10, pm: Math.round(exact.pm) }
        if (m.gm < 6 || m.pm < 30) { return { level: "bad", word: "Too little" } }
        if (m.gm < 8 || m.pm < 45) { return { level: "warn", word: "Fair" } }
        return { level: "good", word: "Good" }
    }

    // Each set of gains flown on the model
    function sets() {
        const { drone, yaw, shape, letter, gains } = state
        const live = live_gains()
        const base = live || gains
        // The log keeps its own gyro filter, everything else is judged with the one on the drone now
        const now = { ...drone, gyro: (live && live_param_cache.INS_GYRO_FILTER?.value) || drone.gyro }
        state.now = now
        state.design = DroneModel.design(now, yaw, base)
        const list = [{ key: "log", title: "This log", g: gains }]
        if (live) { list.push({ key: "live", title: "On the drone now", g: live }) }
        list.push({ key: "model", title: "Calculated", g: state.design.gains })
        list.push({ key: "own", title: "Try your own", g: { ...base, ...own[letter] } })
        const seconds = yaw ? 6 : 3
        for (const s of list) {
            const on = s.key === "log" ? drone : now
            s.margins = DroneModel.margins(s.g, on)
            s.stable = s.margins.gm > 0 && s.margins.pm > 0
            s.command = DroneModel.command(on, s.g, shape, yaw ? 30 : 15, seconds)
            s.gust = DroneModel.gust(on, s.g, 20, seconds)
        }
        return list
    }

    function table(list) {
        const { axis, yaw, letter } = state
        const rows = [
            ["Rate P", axis.rate + "P", "P"], ["Rate I", axis.rate + "I", "I"], ["Rate D", axis.rate + "D", "D"], ["Angle P", axis.angle, "ang"]
        ]
        let html = "<table class='data'><thead><tr><th>Gain</th>" + list.map(s => `<th>${s.title}</th>`).join("") + "</tr></thead><tbody>"
        for (const [title, name, key] of rows) {
            html += `<tr><th>${title}<small>${name}</small></th>` + list.map(s => s.key === "own"
                ? `<td><input type="number" min="0" step="any" value="${+s.g[key].toPrecision(3)}" aria-label="${title} to try" onchange="model_panel.try_gain('${letter}', '${key}', this.value)"></td>`
                : `<td${s.key === "model" ? " class='pick'" : ""}>${gain(s.g[key])}</td>`).join("") + "</tr>"
        }
        const row = (title, note, cell) => { html += `<tr><th>${title}<small>${note}</small></th>` + list.map(s => `<td>${cell(s)}</td>`).join("") + "</tr>" }
        row("Reserve", "Gain and phase margin", s => { const r = reserve(s.margins); return !s.stable ? "<span class='bad'>Unstable</span>" : `<span class="${r.level}">${r.word}</span><small>${number(s.margins.gm, 1)} dB, ${number(s.margins.pm, 0)}°</small>` })
        row("Overshoot", `${yaw ? 30 : 15}° command`, s => !s.stable ? "-" : number(s.command.overshoot, 0) + "%")
        row("Time to 90%", `${yaw ? 30 : 15}° command`, s => !s.stable || s.command.reached === null ? "-" : number(s.command.reached * 1000, 0) + " ms")
        row("Back from a gust", "Within 10% of the peak", s => !s.stable ? "-" : s.gust.back === null ? "Too slow" : number(s.gust.back * 1000, 0) + " ms")
        return html + "</tbody></table>"
    }

    function working() {
        const { drone, yaw, design: d } = state
        const ms = v => number(v * 1000, 1)
        const g = d.gains
        const parts = [`${ms(drone.d)} delay`, `${ms(d.gyro_delay)} gyro filter (${number(state.now.gyro, 0)} Hz)`]
        if (yaw) { parts.push(`${ms(drone.Tm)} motor lag`, `${ms(d.filter_delay)} error filter`) }
        const A = number(drone.A, 1)
        const w = number(d.speed, 2)
        const lines = [
            ["Total delay", `θ = ${parts.join(" + ")} = ${ms(d.delay)} ms`],
            ["Loop speed", `ω = ${d.safety < 1 ? d.safety + " / (2θ)" : "1 / (2θ)"} = ${w} rad/s (${number(d.speed / 2 / Math.PI, 1)} Hz)`],
            ["Rate P", `ω / A = ${w} / ${A} = ${gain(g.P)}`],
            ["Rate I", yaw ? `P / 10 = ${gain(g.I)}` : `P = ${gain(g.I)}`],
            ["Rate D", yaw ? "0: this method uses no D for yaw" : `P × Tm = ${gain(g.P)} × ${number(drone.Tm, 3)} = ${gain(g.D)}, which cancels the motor lag`],
            ["Angle P", `ω / ${yaw ? 2 : 4} = ${gain(g.ang)}`]
        ]
        return lines.map(([a, b]) => `<tr><th>${a}</th><td>${b}</td></tr>`).join("")
    }

    const CONFIG = { displayModeBar: false, responsive: false }
    const chart = (y, more) => ({
        margin: { t: 20, r: 20, l: 60, b: 90 }, showlegend: true, legend: { orientation: "h", y: -0.3 }, hovermode: "x unified",
        xaxis: { title: { text: "Time (s)" } }, yaxis: { title: { text: y } }, ...more
    })
    const seconds = (x, step) => x.filter((_, i) => i % step === 0).map((_, i) => i * step / DroneModel.FS)
    const thin = (x, step) => x.filter((_, i) => i % step === 0)
    const line = (name, x, color, width, dash) => ({
        type: "scatter", mode: "lines", name, x: seconds(x, 4), y: thin(x, 4), line: { width, dash, color: plot_default_color(color) }, hovertemplate: "%{y:.1f}"
    })

    // Redraw what depends on the drone or the gains
    function recalculate() {
        if (!state) { return }
        const list = sets()
        $("model_gains").innerHTML = table(list)
        $("model_working").innerHTML = working()
        const { drone, yaw } = state
        $("model_equation").innerHTML = `turn rate / output = ${number(drone.A, 1)} · ${drone.z ? `(1 + ${drone.z}·s) · ` : ""}e<sup>−${number(drone.d, 3)}·s</sup> / ( s · (${number(drone.Tm, 3)}·s + 1) )`

        const now = list.find(s => s.key === "live") || list[0]
        const r = reserve(now.margins)
        const where = now.key === "live" ? "on the drone now" : "in this log"
        const box = $("model_verdict")
        box.className = "verdict " + r.level
        const text = { bad: "too close to oscillating", warn: "stable, with a fair reserve", good: "stable, with a good reserve" }[r.level]
        box.replaceChildren(
            Object.assign(document.createElement("strong"), { textContent: `${state.axis.name}: the gains ${where} are ${now.stable ? text : "unstable"}` }),
            Object.assign(document.createElement("span"), { textContent: now.stable
                ? `P, I and D together can rise ${number(Math.pow(10, now.margins.gm / 20), 1)} times (${number(now.margins.gm, 1)} dB) before it oscillates. Phase margin ${number(now.margins.pm, 0)}°.`
                : "On this model they oscillate." }))

        const angle = yaw ? 30 : 15
        const limit = { yaxis: { title: { text: "Angle (deg)" }, range: [-0.3 * angle, 1.7 * angle] } }
        Plotly.react("model_command", [
            line("Wanted", list[0].command.wanted, 7, 1.2, "dash"), ...list.map(s => line(s.title, s.command.angle, COLORS[s.key], 1.5, s.key === "own" ? "dot" : undefined))
        ], chart("Angle (deg)", limit), CONFIG)
        const top = Math.max(...list.filter(s => s.stable).map(s => s.gust.peak), 1) * 1.3
        Plotly.react("model_gust", list.map(s => line(s.title, s.gust.angle, COLORS[s.key], 1.5, s.key === "own" ? "dot" : undefined)),
            chart("Angle (deg)", { yaxis: { title: { text: "Angle (deg)" }, range: [-top / 1.5, top] } }), CONFIG)

        const c = DroneModel.compare(state.batches, drone, 10)
        $("model_compare_box").hidden = c === null
        if (c) {
            Plotly.react("model_compare", [line("Flown", c.real, 0, 1.2), line("Model", c.model, 1, 1.5)], chart("Turn rate (deg/s)"), CONFIG)
            $("model_compare_note").textContent = `The busiest 10 s of this log, from ${number(c.time, 0)} s. The model gets only the logged motor output. Slow wind and trim are left out of both lines.`
        }
    }

    function render() {
        $("model_panel").hidden = state === null
        if (state === null) { return }
        const { log_index, axis, letter, fit, sound, drone, batches } = state
        const select = $("model_log")
        select.replaceChildren(...loaded_logs.map((log, i) => new Option(`Log ${i + 1}: ${log.file_name || "opened log"}`, i, false, i === log_index)))
        select.parentElement.hidden = loaded_logs.length < 2
        $("model_title").textContent = `Mathematical model: ${axis.name.toLowerCase()}`
        const shown = fit.ok ? Math.max(0, Math.round(fit.explained * 100)) : 0
        $("model_source").textContent = sound
            ? `Measured from this log. The model explains ${shown}% of the movement between 0.8 and 5 Hz.`
            : "Not measured from this log: " + (batches.length === 0 || !fit.ok ? "there is too little fast logged flying in the chosen time. " : `only ${shown}% of the movement comes from the motors, the rest is mostly wind. `) +
              `These are the drone's numbers from 14 December 2026 at 8.4 kg${letter === "Y" ? ", and for yaw they are only a rough estimate (strength between 5 and 9)" : ""}. ` +
              `To measure it again, fly about 20 seconds of quick ${axis.moves} stick moves.`
        $("model_source").className = sound ? "" : "notice"
        fill_drone(drone)
        recalculate()
    }

    function fill_drone(drone) {
        $("model_A").value = +drone.A.toFixed(1)
        $("model_Tm").value = +(drone.Tm * 1000).toFixed(1)
        $("model_d").value = +(drone.d * 1000).toFixed(1)
    }

    function change_drone() {
        const read = (id, low, high) => Math.min(high, Math.max(low, parseFloat($(id).value) || low))
        Object.assign(state.drone, { A: read("model_A", 0.5, 1000), Tm: read("model_Tm", 1, 500) / 1000, d: read("model_d", 1, 200) / 1000 })
        fill_drone(state.drone)
        recalculate()
    }

    return {
        update, recalculate, change_drone,
        reset_drone() { state.drone = { ...state.start }; fill_drone(state.drone); recalculate() },
        try_gain(letter, key, text) {
            const v = parseFloat(text)
            own[letter] = { ...own[letter], [key]: v >= 0 ? v : 0 }
            recalculate()
        },
        choose_log(i) { chosen_log = i; update() }
    }
})()
