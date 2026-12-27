pragma Singleton
import QtQuick

// One place for colour, type and number formatting. A ground station is read at arm's length,
// often outdoors: high contrast, few hues, and colour reserved for state.
QtObject {
    readonly property color bg: "#080c11"
    readonly property color surface: "#0e141b"
    readonly property color surface2: "#141c25"
    readonly property color surface3: "#1b2530"
    readonly property color border: "#212d39"
    readonly property color borderStrong: "#34434f"
    readonly property color white: "#ffffff"
    readonly property color text: "#e6edf3"
    readonly property color textMuted: "#8d9cab"
    readonly property color textFaint: "#5e6d7c"
    readonly property color accent: "#4cc2ff"
    readonly property color ok: "#3ddc97"
    readonly property color warn: "#f5a524"
    readonly property color danger: "#f0554a"
    readonly property color sky: "#2c6aa6"
    readonly property color ground: "#5b4632"
    readonly property color mapBg: "#0c1116"
    readonly property string family: "Inter"
    readonly property int radius: 6

    function alpha(c, a) { return Qt.rgba(c.r, c.g, c.b, a) }
    function severityColor(s) { return s <= 3 ? danger : (s === 4 ? warn : (s === 5 ? accent : textMuted)) }
    function stateColor(v) {
        if (!v || !v.online) return danger
        return v.flying ? ok : (v.armed ? warn : textMuted)
    }
    function batteryColor(pct) { return pct < 0 ? textMuted : (pct <= 20 ? danger : (pct <= 35 ? warn : ok)) }
    function fixed(v, digits) {
        var s = (isFinite(v) ? v : 0).toFixed(digits)
        return Number(s) === 0 ? (0).toFixed(digits) : s      // never show "-0.0"
    }
    function clock(seconds) {
        var s = Math.max(0, Math.floor(seconds)), m = Math.floor(s / 60), r = s % 60
        return (m < 10 ? "0" : "") + m + ":" + (r < 10 ? "0" : "") + r
    }
    function distance(m) {
        if (!isFinite(m)) return "-"
        return m >= 1000 ? (m / 1000).toFixed(m >= 10000 ? 1 : 2) + " km" : Math.round(m) + " m"
    }
    function count(n) {
        if (n >= 1e6) return (n / 1e6).toFixed(2) + " M"
        if (n >= 1e4) return (n / 1e3).toFixed(1) + " k"
        return Math.round(n).toString()
    }

    // Icons: 24 x 24 stroke paths, drawn by Icon.qml.
    readonly property var icons: ({
        "plus": "M12 5v14M5 12h14",
        "minus": "M5 12h14",
        "x": "M6 6l12 12M18 6L6 18",
        "check": "M5 12.5l4.5 4.5L19 7.5",
        "play": "M7 4.5v15l12-7.5z",
        "pause": "M8 5v14M16 5v14",
        "restart": "M4 4v6h6M4.9 14.5a8 8 0 1 0 1.6-8.3L4 10",
        "upload": "M12 16V4M7 9l5-5 5 5M4 20h16",
        "download": "M12 4v12M7 11l5 5 5-5M4 20h16",
        "trash": "M4 7h16M9 7V4h6v3M6.5 7l1 13h9l1-13",
        "target": "M12 2.5v5M12 16.5v5M2.5 12h5M16.5 12h5M8 12a4 4 0 1 0 8 0a4 4 0 1 0-8 0",
        "layers": "M12 3l9 5-9 5-9-5zM3 12.5l9 5 9-5M3 17l9 5 9-5",
        "home": "M4 11l8-7 8 7M6 9.5V20h12V9.5",
        "route": "M4 19a2 2 0 1 0 4 0a2 2 0 1 0-4 0M16 5a2 2 0 1 0 4 0a2 2 0 1 0-4 0M8 19h7.5a3.5 3.5 0 0 0 0-7h-7a3.5 3.5 0 0 1 0-7H16",
        "list": "M9 6h11M9 12h11M9 18h11M4 6h1M4 12h1M4 18h1",
        "activity": "M3 12h4l3-8 4 16 3-8h4",
        "alert": "M12 4l9 16H3zM12 10v4.5M12 17v.5",
        "move": "M12 3v18M3 12h18M9 6l3-3 3 3M9 18l3 3 3-3M6 9l-3 3 3 3M18 9l3 3-3 3",
        "polygon": "M5 8l8-4 6 6-3 9H7z",
        "pin": "M12 21s-6.5-6-6.5-11a6.5 6.5 0 0 1 13 0c0 5-6.5 11-6.5 11zM9.8 10a2.2 2.2 0 1 0 4.4 0a2.2 2.2 0 1 0-4.4 0",
        "send": "M21 3L10 14M21 3l-7 18-4-7-7-4z",
        "gauge": "M4 16a8 8 0 0 1 16 0M12 16l4-6",
        "sliders": "M4 7h10M18 7h2M4 17h2M10 17h10M16 4.5v5M8 14.5v5",
        "plug": "M9 3v5M15 3v5M6 8h12v3a6 6 0 0 1-12 0zM12 17v4",
        "arrow-up": "M12 20V5M6 11l6-6 6 6",
        "arrow-down": "M12 4v15M6 13l6 6 6-6",
        "fit": "M4 9V4h5M20 9V4h-5M4 15v5h5M20 15v5h-5",
        "power": "M12 3v9M6.3 6.8a8 8 0 1 0 11.4 0",
        "hold": "M12 3a9 9 0 1 0 0 18a9 9 0 1 0 0-18M9.5 8.5v7M14.5 8.5v7",
        "chevron-down": "M6 9l6 6 6-6"
    })
}
