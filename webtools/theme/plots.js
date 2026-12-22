// Makes the review tools' Plotly charts follow the page theme and width.
// Load it after plotly.min.js and before the tool's own script.
(() => {
    const root = document.documentElement
    const plots = new Set()

    // plot_default_color() in Plotly_helpers.js returns the first set. They are too dark on a dark page.
    const LIGHT = ["#1f77b4", "#ff7f0e", "#2ca02c", "#d62728", "#9467bd", "#8c564b", "#e377c2", "#7f7f7f", "#bcbd22", "#17becf", "rgba(100, 100, 100, 0.2)"]
    const DARK = ["#5fb0ee", "#ffa04d", "#6fd06f", "#ff7b76", "#c09ae6", "#c99a8c", "#f0a3db", "#b5b5b5", "#d9da55", "#4fd6e3", "rgba(190, 190, 190, 0.2)"]
    const INKS = ["#000000", "#262423", "#ebe9e2"]

    const token = name => getComputedStyle(root).getPropertyValue(name).trim()

    function recolour(value) {
        const dark = root.dataset.theme === "dark"
        if (INKS.includes(value)) {
            return token("--text")
        }
        const index = (dark ? LIGHT : DARK).indexOf(value)
        return index < 0 ? value : (dark ? DARK : LIGHT)[index]
    }

    // Replace colours the tools set themselves, in place: they keep references to these objects.
    function recolour_object(object) {
        for (const [key, value] of Object.entries(object)) {
            if (typeof value === "string") {
                if (key === "color" || key === "fillcolor") {
                    object[key] = recolour(value)
                }
            } else if (value !== null && typeof value === "object" && key !== "template" && key !== "range") {
                recolour_object(value)
            }
        }
    }

    // Template values are defaults: anything a tool sets in its layout still wins.
    function template() {
        const text = token("--text")
        const surface = token("--surface")
        // The sunlight theme's lines are black: too heavy behind data.
        const grid = root.dataset.theme === "sunlight" ? "#c4c4c4" : token("--line")
        const axis = { color: text, gridcolor: grid, zerolinecolor: grid }
        const axis_3d = { ...axis, backgroundcolor: surface }
        return { layout: {
            paper_bgcolor: surface,
            plot_bgcolor: surface,
            font: { color: text, family: token("--body") },
            colorway: (root.dataset.theme === "dark" ? DARK : LIGHT).slice(0, 10),
            xaxis: axis,
            yaxis: axis,
            scene: { bgcolor: surface, xaxis: axis_3d, yaxis: axis_3d, zaxis: axis_3d },
            shapedefaults: { line: { color: text } },
            modebar: { bgcolor: "rgba(0,0,0,0)", color: token("--muted"), activecolor: token("--accent") },
        } }
    }

    function dress(data, layout) {
        for (const trace of data || []) {
            // Thin lines, so dense logs stay readable. Plotly's own default is 2, the tools use 4 to highlight.
            // Results are below 2, so dressing the same trace again changes nothing.
            if ([undefined, "scatter", "scattergl"].includes(trace.type) && (trace.line?.width ?? 2) >= 2) {
                trace.line = Object.assign(trace.line || {}, { width: trace.line?.width > 2 ? 1.75 : 1.2 })
            }
            for (const part of [trace.line, trace.marker]) {
                if (typeof part?.color === "string") {
                    part.color = recolour(part.color)
                }
            }
            if (typeof trace.fillcolor === "string") {
                trace.fillcolor = recolour(trace.fillcolor)
            }
        }
        recolour_object(layout)
        layout.template = template()
    }

    const element = plot => typeof plot === "string" ? document.getElementById(plot) : plot

    // Resize outside the observer callback: resizing inside it raises a window error, which the tools report in an alert.
    const waiting = new Set()
    const observer = new ResizeObserver(entries => {
        for (const entry of entries) {
            if (waiting.has(entry.target)) {
                continue
            }
            waiting.add(entry.target)
            setTimeout(() => {
                const plot = entry.target
                waiting.delete(plot)
                const drawn = plot._fullLayout
                if (drawn && plot.clientWidth > 0 && Math.abs(drawn.width - plot.clientWidth) > 1) {
                    Plotly.Plots.resize(plot).catch(() => { /* hidden or removed meanwhile */ })
                }
            }, 80)
        }
    })

    const { newPlot, react, redraw } = Plotly
    const themed = draw => (plot, data, layout = {}, config) => {
        dress(data, layout)
        plots.add(element(plot))
        observer.observe(element(plot))
        return draw(plot, data, layout, config)
    }
    Plotly.newPlot = themed(newPlot)
    Plotly.react = themed(react)
    Plotly.redraw = plot => {
        const { data, layout } = element(plot)
        if (layout) {
            dress(data, layout)
        }
        return redraw(plot)
    }

    new MutationObserver(() => {
        for (const plot of plots) {
            if (!plot.isConnected) {
                plots.delete(plot)
            } else if (plot.layout) {
                Plotly.redraw(plot)
            }
        }
    }).observe(root, { attributeFilter: ["data-theme"] })
})()
