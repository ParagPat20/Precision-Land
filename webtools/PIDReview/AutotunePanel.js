// AUTOTUNE panel of PID Review: measures the drone from the loaded log and flies ArduCopter's AUTOTUNE on it.
// The maths is in AutotuneModel.js. Nothing here writes to the drone.
const autotune_panel = (() => {
    const WIND_RUNS = 8
    const NEEDED = 0.92    // share of the movement the measured drone must explain
    const AXES = {
        R: { name: "Roll", rate: "ATC_RAT_RLL_", angle: "ATC_ANG_RLL_P" },
        P: { name: "Pitch", rate: "ATC_RAT_PIT_", angle: "ATC_ANG_PIT_P" },
        Y: { name: "Yaw", rate: "ATC_RAT_YAW_", angle: "ATC_ANG_YAW_P" }
    }
    const $ = id => document.getElementById(id)
    let chosen_log = null    // null follows the newest log
    let result = null
    let twitch = 0

    const number = (v, digits) => Number.isFinite(v) ? v.toFixed(digits) : "-"
    const percent = v => (v > 0 ? "+" : "") + Math.round(v) + "%"
    const significant = v => v === 0 ? "0" : v < 0.1 ? v.toFixed(4) : v < 1 ? v.toFixed(3) : v.toFixed(2)

    // "log" and "drone" both offer values by name, so the same code reads either
    function read_gains(axis, value) {
        const of = (name, other) => { const v = value(axis.rate + name); return Number.isFinite(v) ? v : other }
        return {
            P: of("P", 0), I: of("I", 0), D: of("D", 0), ff: of("FF", 0),
            fltt: of("FLTT", 0), flte: of("FLTE", 0), fltd: of("FLTD", 0), ang: value(axis.angle)
        }
    }

    function read_craft(letter, value) {
        const first = (fallback, ...options) => {
            for (const [name, scale] of options) {
                const v = value(name)
                if (Number.isFinite(v)) { return v * scale }
            }
            return fallback
        }
        const yaw = letter === "Y"
        // Names and units changed in ArduCopter 4.7: centidegrees before, degrees now
        return {
            yaw,
            lean: first(30, ["ATC_ANGLE_MAX", 1], ["ANGLE_MAX", 0.01]),
            hover: first(0.35, ["MOT_THST_HOVER", 1]),
            accel: first(0, [`ATC_ACC_${letter}_MAX`, 1], [`ATC_ACCEL_${letter}_MAX`, 0.01]) || (yaw ? 90 : 720),
            rate_max: first(0, [`ATC_RATE_${letter}_MAX`, 1]),
            tc: first(0.15, ["ATC_INPUT_TC", 1]) || 0.15,
            aggr: first(0.075, ["AUTOTUNE_AGGR", 1]),
            gmbk: first(0.25, ["AUTOTUNE_GMBK", 1]),
            min_d: first(0.0005, ["AUTOTUNE_MIN_D", 1])
        }
    }

    // Logged stretches inside the chosen time range
    function read_batches(PID) {
        const from = parseFloat($("TimeStart").value)
        const to = parseFloat($("TimeEnd").value)
        const batches = []
        for (const set of PID.sets) {
            for (const batch of set || []) {
                let a = 0, b = batch.time.length
                while (a < b && batch.time[a] < from) { a++ }
                while (b > a && batch.time[b - 1] > to) { b-- }
                if (b - a > 1) {
                    const cut = x => x.slice(a, b)
                    batches.push({ rate: batch.sample_rate, tar: cut(batch.Tar), act: cut(batch.Act), out: cut(batch.Out) })
                }
            }
        }
        return batches
    }

    function calculate(log_index) {
        const log = loaded_logs[log_index]
        const PID = log[get_axis_index()]
        if (log.build_type !== 2 || !PID?.have_data) {
            return null
        }
        const letter = PID.id[1] || PID.id[0].slice(-1)
        const axis = AXES[letter]
        const value = name => log.all_params.get(name)
        const batches = read_batches(PID)
        const rate = Math.max(0, ...batches.map(b => b.rate))
        const out = { log_index, letter, axis, rate, gains: read_gains(axis, value), craft: read_craft(letter, value) }
        if (!Number.isFinite(out.gains.ang)) {
            out.problem = `This log has no ${axis.angle}, so AUTOTUNE cannot be worked out from it.`
            return out
        }
        if (batches.length === 0 || !(rate > 0)) {
            out.problem = "There is no flying in the chosen analysis time. Choose a longer time and press Calculate."
            return out
        }
        if (rate < 40) {
            out.problem = `This message is logged ${rate.toFixed(0)} times a second. At least 40 is needed: pick a RATE axis above, or turn on fast attitude logging in LOG_BITMASK.`
            return out
        }
        const drone = AutotuneModel.measure(batches, value("INS_GYRO_FILTER") || 20)
        if (!drone.ok) {
            out.problem = "Too little flying in this time range to measure the drone. About 20 seconds of quick stick moves is enough."
            return out
        }
        out.drone = drone
        // In calm flights the wind leaks into the measurement and makes the delay look twice as long, which would
        // call good gains dangerous. In 23 logs of one drone the sound results explained 94% or more, the wrong ones 90% or less.
        if (drone.explained < NEEDED || drone.miss > 0.08) {
            const moves = { R: "left and right", P: "forward and back", Y: "yaw" }[letter]
            out.problem = `The movement in this log is not clear enough to measure the drone on this axis: ${Math.max(0, Math.round(drone.explained * 100))}% of it is explained by the motors, and ${NEEDED * 100}% is needed. ` +
                `The rest is mostly wind. Fly about 20 seconds of quick ${moves} stick moves in calm air and load that log.`
            return out
        }
        out.margins = AutotuneModel.margins(out.gains, drone)
        out.calm = AutotuneModel.autotune(drone, out.gains, out.craft, { keep: true })
        out.calm_margins = AutotuneModel.margins(out.calm.gains, drone)

        const longest = batches.filter(b => b.rate >= 40).reduce((a, b) => b.act.length > a.act.length ? b : a)
        const wind = AutotuneModel.disturbance(longest, drone)
        out.windy = []
        for (let i = 0; i < WIND_RUNS; i++) {
            out.windy.push(AutotuneModel.autotune(drone, out.gains, out.craft, { wind, from: Math.floor(wind.length * i / WIND_RUNS) }))
        }
        return out
    }

    // ---------------------------------------------------------------- page
    // Same limits as the gain simulator
    function reserve(m) {
        if (m.gm < 6 || m.pm < 30) { return { level: "bad", word: "Too little" } }
        if (m.gm < 8 || m.pm < 45) { return { level: "warn", word: "Fair" } }
        return { level: "good", word: "Good" }
    }

    function verdict(r) {
        const now = reserve(r.margins)
        const margin = `${number(r.margins.gm, 1)} dB and ${number(r.margins.pm, 0)}°`
        const head = {
            bad: `${r.axis.name} is close to oscillating on the gains in this log`,
            warn: `${r.axis.name} is stable on the gains in this log, with a fair reserve`,
            good: `${r.axis.name} is stable on the gains in this log, with a good reserve`
        }[now.level]
        let text = `Reserve before it oscillates: ${margin}. `
        if (r.calm.ok) {
            const change = (r.calm.gains.P / r.gains.P - 1) * 100
            text += Math.abs(change) < 8 ? "AUTOTUNE would keep rate P about where it is. " :
                `AUTOTUNE would ${change < 0 ? "lower" : "raise"} rate P by ${Math.abs(Math.round(change))}%. `
        } else {
            text += `AUTOTUNE would not finish: ${r.calm.why}. `
        }
        return { level: now.level, head, text }
    }

    function live_gains(r) {
        const cache = typeof live_param_cache === "undefined" ? null : live_param_cache
        const value = name => cache?.[name]?.value
        return Number.isFinite(value(r.axis.rate + "P")) && Number.isFinite(value(r.axis.angle)) ? read_gains(r.axis, value) : null
    }

    function gains_table(r) {
        const yaw = r.craft.yaw
        const live = live_gains(r)
        const good = r.windy.filter(w => w.ok)
        const rows = [
            ["Rate P", r.axis.rate + "P", g => g.P],
            ["Rate I", r.axis.rate + "I", g => g.I],
            yaw ? ["Error filter", r.axis.rate + "FLTE", g => g.flte] : ["Rate D", r.axis.rate + "D", g => g.D],
            ["Angle P", r.axis.angle, g => g.ang]
        ]
        let html = `<table class="data"><thead><tr><th>Gain</th><th>This log</th>${live ? "<th>On the drone now</th>" : ""}<th>AUTOTUNE</th><th>Change from this log</th><th>AUTOTUNE in this log's wind</th></tr></thead><tbody>`
        for (const [title, name, get] of rows) {
            const now = get(r.gains), then = get(r.calm.gains)
            const spread = good.map(w => get(w.gains))
            html += `<tr><th>${title}<small>${name}</small></th><td>${significant(now)}</td>`
            if (live) { html += `<td>${significant(get(live))}</td>` }
            html += r.calm.ok ? `<td class="pick">${significant(then)}</td><td>${now > 0 ? percent((then / now - 1) * 100) : "-"}</td>` : "<td>-</td><td>-</td>"
            html += `<td>${good.length ? significant(Math.min(...spread)) + " to " + significant(Math.max(...spread)) : "-"}</td></tr>`
        }
        const cell = m => { const s = reserve(m); return `<td><span class="${s.level}">${s.word}</span><small>${number(m.gm, 1)} dB, ${number(m.pm, 0)}°</small></td>` }
        html += `<tr><th>Reserve<small>Gain and phase margin</small></th>${cell(r.margins)}`
        if (live) { html += cell(AutotuneModel.margins(live, r.drone)) }
        html += `${r.calm.ok ? cell(r.calm_margins) : "<td>-</td>"}<td></td><td>${good.length} of ${WIND_RUNS} runs finished</td></tr></tbody></table>`
        return html
    }

    // What one twitch showed and what AUTOTUNE did about it
    function explain(t, craft) {
        const unit = t.by_angle ? "°" : "°/s"
        const peak = `Peak ${number(t.peak, 1)} of ${number(t.target, 1)}${unit}`
        const bounce = `bounce-back ${number(t.peak > 0 ? (t.peak - t.low) / t.peak * 100 : 0, 1)}% (limit ${number(craft.aggr * 100, 1)}%)`
        const past = (t.peak / t.target - 1) * 100
        const over = `${number(Math.abs(past), 1)}% ${past < 0 ? "below" : "past"} the target (limit ${number(craft.aggr * 50, 2)}% past)`
        const d = craft.yaw ? "the error filter" : "D"
        const seen = t.stage < 2 ? `${peak}, ${bounce}.` : `${peak}, ${over}.`
        const agreed = {
            0: "It bounces back too much, so the edge of D is found",
            1: "The bounce-back is small enough",
            2: "It passes the target by more than the limit, so the edge of P is found",
            3: "The overshoot is small enough",
            4: "It overshoots by more than the limit, so the edge of angle P is found"
        }[t.stage]
        const did = {
            agree: `${agreed}: agreeing twitch ${t.agreed} of ${AutotuneModel.NEED}.`,
            skip: "Not counted: AUTOTUNE skips one result after a success, so a single odd twitch cannot undo it.",
            abort: "It leaned too far, so the twitch is thrown away and flown again.",
            p_down: "It went past the target, so P goes down 5% before D can be judged.",
            p_up: t.stage === 2 ? "It did not overshoot enough yet, so P goes up 5%." : "It did not reach 80% of the target, so P goes up 5% before D can be judged.",
            d_up: `Little bounce-back, so ${d} goes up 10%.`,
            d_down: `Too much bounce-back, so ${d} goes down 5%.`,
            both_down: `Bounce-back came back, so P and ${d} both go down 5%.`,
            sp_down: "It overshoots, so angle P goes down 5%.",
            sp_up: "It does not overshoot enough yet, so angle P goes up 5%."
        }[t.said] || ""
        let end = ""
        if (t.end_stage) {
            end = " This stage is finished."
            if (t.stage === 2) { end += ` P${craft.yaw ? "" : " and D"} drop${craft.yaw ? "s" : ""} ${Math.round(craft.gmbk * 100)}% for safety (AUTOTUNE_GMBK).` }
            if (t.stage === 4) { end += ` Angle P drops ${Math.round((1 - (1 - craft.gmbk) * (1 - craft.aggr)) * 100)}% for safety.` }
        }
        return `${seen} ${did}${end}`
    }

    const dashed = { dash: "dash", width: 2 }

    function draw_history() {
        const { calm, craft, gains } = result
        const x = calm.log.map((_, i) => i + 1)
        const start = { P: gains.P, D: calm.log[0].used.D, sp: gains.ang }
        const line = (name, key, color) => ({
            type: "scatter", mode: "lines", name, x, y: calm.log.map(t => t.after[key] / start[key] * 100),
            customdata: calm.log.map(t => significant(t.after[key])), line: { width: 3, shape: "hv", color: plot_default_color(color) },
            hovertemplate: "%{customdata} (%{y:.0f}%)"
        })
        const shapes = [], annotations = []
        const narrow = $("autotune_history").clientWidth < 500
        let from = 0
        for (let i = 0; i < calm.log.length; i++) {
            if (i + 1 < calm.log.length && calm.log[i + 1].stage === calm.log[i].stage) { continue }
            const stage = calm.log[i].stage
            if (stage % 2) {
                shapes.push({ type: "rect", xref: "x", yref: "paper", x0: from + 0.5, x1: i + 1.5, y0: 0, y1: 1, fillcolor: "rgba(100, 100, 100, 0.2)", line: { width: 0 }, layer: "below" })
            }
            annotations.push({ x: (from + i) / 2 + 1, y: 1, yref: "paper", yanchor: "bottom", showarrow: false, textangle: narrow ? -65 : -30, text: stage_name(stage, craft) })
            from = i + 1
        }
        shapes.push({ type: "line", xref: "x", yref: "paper", x0: twitch + 1, x1: twitch + 1, y0: 0, y1: 1, line: dashed })
        Plotly.react("autotune_history", [
            line("Rate P", "P", 0), line(craft.yaw ? "Error filter" : "Rate D", "D", 1), line("Angle P", "sp", 2)
        ], {
            shapes, annotations, hovermode: "x unified", margin: { t: 90, r: 20, l: 60, b: 90 }, showlegend: true, legend: { orientation: "h", y: -0.3 },
            xaxis: { title: { text: "Twitch" }, range: [0.5, calm.log.length + 0.5] }, yaxis: { title: { text: "% of this log's gain" }, rangemode: "tozero" }
        }, { displayModeBar: false, responsive: false })
    }

    function stage_name(stage, craft) {
        const name = AutotuneModel.STAGES[stage]
        return craft.yaw ? name.replace("Rate D", "Filter") : name
    }

    function draw_twitch() {
        const { calm, craft } = result
        const t = calm.log[twitch]
        const time = t.trace.map((_, i) => i / AutotuneModel.FS * 1000)
        const end = time[time.length - 1]
        const top_at = t.trace.indexOf(t.trace.reduce((a, b) => b > a ? b : a))
        const level = (name, y, dash) => ({ type: "scatter", mode: "lines", name, x: [0, end], y: [y, y], line: { width: 2, dash, color: plot_default_color(dash === "dot" ? 3 : 7) }, hoverinfo: "skip" })
        const traces = [
            { type: "scatter", mode: "lines", name: t.by_angle ? "Angle turned" : "Turn rate", x: time, y: t.trace, line: { width: 4, color: plot_default_color(0) } },
            level("Target", t.target, "dash")
        ]
        if (t.stage >= 2) { traces.push(level("Overshoot limit", t.top, "dot")) }
        if (t.stage < 2) { traces.push(level("Bounce-back limit", t.peak * (1 - craft.aggr), "dot")) }
        traces.push({ type: "scatter", mode: "markers", name: "Peak", x: [time[top_at]], y: [t.trace[top_at]], marker: { size: 12, color: plot_default_color(1) } })
        Plotly.react("autotune_twitch", traces, {
            margin: { t: 20, r: 20, l: 60, b: 90 }, showlegend: true, legend: { orientation: "h", y: -0.3 },
            xaxis: { title: { text: "Time (ms)" } }, yaxis: { title: { text: t.by_angle ? "Angle (deg)" : "Turn rate (deg/s)" }, rangemode: "tozero" }
        }, { displaylogo: false, responsive: false })
        const gain = (title, v) => `${title} <b>${significant(v)}</b>`
        $("autotune_step").innerHTML = `<b>Twitch ${twitch + 1} of ${calm.log.length}: ${stage_name(t.stage, craft)}.</b> ${explain(t, craft)}`
        $("autotune_used").innerHTML = "Flown on: " + [gain("rate P", t.used.P), gain(craft.yaw ? "error filter" : "rate D", t.used.D), gain("angle P", t.used.sp)].join(", ")
        $("autotune_slider").value = twitch + 1
        $("autotune_prev").disabled = twitch === 0
        $("autotune_next").disabled = twitch === calm.log.length - 1
    }

    function show_twitch(index) {
        twitch = Math.max(0, Math.min(result.calm.log.length - 1, index))
        draw_twitch()
        Plotly.relayout("autotune_history", { [`shapes[${$("autotune_history").layout.shapes.length - 1}].x0`]: twitch + 1, [`shapes[${$("autotune_history").layout.shapes.length - 1}].x1`]: twitch + 1 })
    }

    function show_gains() {
        if (result?.calm) { $("autotune_gains").innerHTML = gains_table(result) }
    }

    function render() {
        const panel = $("autotune_panel")
        panel.hidden = result === null
        if (result === null) { return }
        const select = $("autotune_log")
        select.replaceChildren(...loaded_logs.map((log, i) => new Option(`Log ${i + 1}: ${log.file_name || "opened log"}`, i, false, i === result.log_index)))
        select.parentElement.hidden = loaded_logs.length < 2
        $("autotune_title").textContent = `AUTOTUNE analysis: ${result.axis.name.toLowerCase()}`

        const said = result.problem ? { level: "warn", head: `No ${result.axis.name.toLowerCase()} result from this log`, text: result.problem } : verdict(result)
        const box = $("autotune_verdict")
        box.className = "verdict " + said.level
        box.replaceChildren(Object.assign(document.createElement("strong"), { textContent: said.head }), Object.assign(document.createElement("span"), { textContent: said.text }))

        $("autotune_body").hidden = !!result.problem
        if (result.problem) { return }
        show_gains()
        const { drone, calm, craft } = result
        $("autotune_drone").innerHTML = [
            ["Strength", number(drone.A, 0), "rad/s² at full output"],
            ["Motor lag", number(drone.Tm * 1000, 0), "ms"],
            ["Delay", number(drone.d * 1000, 0), "ms"],
            ["Movement explained", Math.round(drone.explained * 100), "%"]
        ].map(([title, v, unit]) => `<div><dt>${title}</dt><dd>${v} <small>${unit}</small></dd></div>`).join("")
        $("autotune_rules").textContent = `AUTOTUNE settings used: AGGR ${significant(craft.aggr)}, GMBK ${significant(craft.gmbk)}, lean limit ${number(craft.lean, 0)}°.`
        $("autotune_time").textContent = calm.ok ? `${calm.twitches} twitches in still air. Move the slider to see what each one showed and which gain it changed.` : `AUTOTUNE stopped after ${calm.twitches} twitches: ${calm.why}.`
        $("autotune_twitches").hidden = calm.log.length === 0
        if (calm.log.length) {
            $("autotune_slider").max = calm.log.length
            // Open on the last twitch of rate P: the one that decides P
            const decides = calm.log.findLastIndex(t => t.stage === 2)
            twitch = decides >= 0 ? decides : calm.log.length - 1
            draw_history()
            draw_twitch()
        }
    }

    function update() {
        if (loaded_logs.length === 0) { return }
        result = calculate(chosen_log ?? loaded_logs.length - 1)
        render()
    }

    return { update, show_gains, show_twitch, step: by => show_twitch(twitch + by), choose_log(i) { chosen_log = i; update() } }
})()
