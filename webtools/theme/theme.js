// Theme choice and the top menu shared by the drone's WebTools pages.
// Load it in <head> (not deferred) so the theme is set before the first paint, then put
// <site-nav></site-nav> at the top of <body>. To add a page to the menu, add it to TOOLS.
(() => {
    const ROOT = new URL("..", document.currentScript.src)
    const TOOLS = [
        ["CodebaseParams", "Codebase Params"],
        ["ParamViewer", "CUAV (ArduPilot) Params"],
        ["ServoConfig", "Servo Config & Test"],
        ["FlightVideos", "Flight Videos"],
        ["LogFinder", "Log Finder"],
    ]
    const icon = path => `<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true">${path}</svg>`
    const THEMES = {
        light: ["Light theme", icon('<path d="M4 19h16M7 15a5 5 0 0 1 10 0M12 6V3M4.5 9.500 2.500 8M19.500 9.500l2-1.500"/>')],
        dark: ["Dark theme", icon('<path d="M20 14.500A8.500 8.500 0 0 1 9.500 4a8.500 8.500 0 1 0 10.500 10.500Z"/>')],
        sunlight: ["Sunlight theme: maximum contrast for outdoors", icon('<circle cx="12" cy="12" r="5" fill="currentColor"/><path d="M12 1v3M12 20v3M1 12h3M20 12h3M4.200 4.200l2.100 2.100M17.700 17.700l2.100 2.100M4.200 19.800l2.100-2.100M17.700 6.300l2.100-2.100"/>')],
    }
    const KEY = "webtools-theme"
    const systemDark = matchMedia("(prefers-color-scheme: dark)")

    function savedTheme() {
        try {
            const theme = localStorage.getItem(KEY)
            return theme in THEMES ? theme : null
        } catch { return null }
    }

    // Until the user picks one, follow the device's light/dark setting.
    function applyTheme(chosen) {
        const theme = chosen || savedTheme() || (systemDark.matches ? "dark" : "light")
        document.documentElement.dataset.theme = theme
        for (const button of document.querySelectorAll(".nav-themes button")) {
            button.setAttribute("aria-pressed", button.dataset.set === theme)
        }
    }
    applyTheme()
    systemDark.addEventListener("change", () => applyTheme())
    addEventListener("storage", event => { if (event.key === KEY) applyTheme() })

    customElements.define("site-nav", class extends HTMLElement {
        connectedCallback() {
            const here = location.pathname
            const links = TOOLS.map(([dir, name]) => {
                const current = here.includes(`/${dir}/`) ? ' aria-current="page"' : ""
                return `<a href="${ROOT}${dir}/index.html"${current}>${name.replace("&", "&amp;")}</a>`
            }).join("")
            const isHome = here === ROOT.pathname || here === ROOT.pathname + "index.html"
            const themes = Object.entries(THEMES).map(([id, [label, svg]]) =>
                `<button type="button" data-set="${id}" title="${label}" aria-label="${label}">${svg}</button>`).join("")
            this.innerHTML = `
                <nav class="nav" aria-label="WebTools">
                  <a class="nav-home" href="${ROOT}index.html"${isHome ? ' aria-current="page"' : ""} title="All tools">
                    <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.500" stroke-linejoin="miter" aria-hidden="true"><path d="M12 3 21 21 12 15.500 3 21Z"/></svg>
                    Victoris</a>
                  <div class="nav-links">${links}<a href="${ROOT}index.html"${isHome ? ' aria-current="page"' : ""}>All Tools</a></div>
                  <span class="nav-ip" title="Raspberry Pi IP address" hidden></span>
                  <div class="nav-themes" role="group" aria-label="Theme">${themes}</div>
                </nav>`
            for (const button of this.querySelectorAll(".nav-themes button")) {
                button.onclick = () => {
                    try { localStorage.setItem(KEY, button.dataset.set) } catch { /* private mode: lasts for this page */ }
                    // Without this, buttons fade to their new colours after the rest of the page.
                    document.documentElement.classList.add("theme-switching")
                    applyTheme(button.dataset.set)
                    requestAnimationFrame(() => requestAnimationFrame(() =>
                        document.documentElement.classList.remove("theme-switching")))
                }
            }
            applyTheme()
            // Stays hidden when the page is not served by the drone.
            fetch("/api/address").then(reply => reply.ok ? reply.json() : null).then(data => {
                if (!data?.ip) return
                const label = this.querySelector(".nav-ip")
                label.textContent = data.ip
                label.hidden = false
            }).catch(() => {})
            // On a phone the menu scrolls sideways: bring the current page's link into view.
            const strip = this.querySelector(".nav-links")
            const current = strip.querySelector("[aria-current]")
            if (current && current.offsetLeft + current.offsetWidth > strip.offsetLeft + strip.clientWidth) strip.scrollLeft = current.offsetLeft - strip.offsetLeft - 24
        }
    })
})()
