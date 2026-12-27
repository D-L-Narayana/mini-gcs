pragma ComponentBehavior: Bound
import QtQuick
import MiniGcs

// The map: raster tiles (TileLayer, C++ scene graph), trails and routes (PolylineItem, C++ scene
// graph) and a handful of QML markers on top. The view is a centre in normalised Web-Mercator
// coordinates plus a fractional zoom; everything on the map is positioned from those three numbers.
Item {
    id: map
    clip: true

    property real viewX: 0.7174311     // 17.5110 N, 78.2752 E: the simulator's home, near Hyderabad
    property real viewY: 0.4505829
    property real zoom: 16.6
    property string tool: "pan"       // pan | waypoint | survey | goto
    property string style: "satellite"
    property bool follow: false
    property bool compact: false
    property real cursorLat: NaN
    property real cursorLon: NaN
    readonly property real worldSize: 256 * Math.pow(2, zoom)
    // Raster sources. Each provider has its own usage terms; the attribution is always on screen.
    readonly property var styles: ({
        "satellite": { "label": "Satellite", "filter": "", "maxZoom": 17,
                       "url": "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}",
                       "credit": "Imagery © Esri, Maxar, Earthstar Geographics" },
        "dark": { "label": "Dark", "filter": "dark", "maxZoom": 19,
                  "url": "https://tile.openstreetmap.org/{z}/{x}/{y}.png",
                  "credit": "© OpenStreetMap contributors" },
        "streets": { "label": "Streets", "filter": "", "maxZoom": 19,
                     "url": "https://tile.openstreetmap.org/{z}/{x}/{y}.png",
                     "credit": "© OpenStreetMap contributors" }
    })
    readonly property var styleOrder: ["satellite", "dark", "streets"]

    // ---- projection --------------------------------------------------------------------------
    function mercX(lon) { return (lon + 180) / 360 }
    function mercY(lat) {
        var r = Math.max(-85.0511, Math.min(85.0511, lat)) * Math.PI / 180
        return (1 - Math.log(Math.tan(r) + 1 / Math.cos(r)) / Math.PI) / 2
    }
    function sx(lon) { return (mercX(lon) - viewX) * worldSize + width / 2 }
    function sy(lat) { return (mercY(lat) - viewY) * worldSize + height / 2 }
    function lonAt(px) { return ((px - width / 2) / worldSize + viewX) * 360 - 180 }
    function latAt(py) {
        var n = Math.PI * (1 - 2 * ((py - height / 2) / worldSize + viewY))
        return Math.atan((Math.exp(n) - Math.exp(-n)) / 2) * 180 / Math.PI
    }
    function centerOn(lat, lon) { viewX = mercX(lon); viewY = mercY(lat) }
    function applyZoom(px, py, z) {   // zoom while keeping the point under (px, py) where it is
        var ax = (px - width / 2) / worldSize + viewX
        var ay = (py - height / 2) / worldSize + viewY
        zoom = Math.max(3, Math.min(20, z))
        viewX = ax - (px - width / 2) / worldSize
        viewY = Math.max(0.02, Math.min(0.98, ay - (py - height / 2) / worldSize))
    }
    function zoomTo(px, py, z) {
        zoomAnim.stop()
        zoomFocus = Qt.point(px, py)
        zoomAnim.from = zoom
        zoomAnim.to = Math.max(3, Math.min(20, z))
        zoomAnim.start()
    }
    function fitFleet() {
        var n = Gcs.fleet.count, lo = [1, 1], hi = [0, 0], any = false
        for (var i = 0; i < n; ++i) {
            var v = Gcs.fleet.at(i)
            if (!v || !v.hasPosition) continue
            var spots = [[v.lon, v.lat]]
            if (v.hasHome) spots.push([v.homeLon, v.homeLat])
            if (v.hasTarget) spots.push([v.targetLon, v.targetLat])
            for (var k = 0; k < spots.length; ++k) {
                var px = mercX(spots[k][0]), py = mercY(spots[k][1])
                lo = [Math.min(lo[0], px), Math.min(lo[1], py)]
                hi = [Math.max(hi[0], px), Math.max(hi[1], py)]
            }
            any = true
        }
        var path = Gcs.mission.path
        for (var j = 0; j < path.length; ++j) {
            var qx = mercX(path[j].x), qy = mercY(path[j].y)
            lo = [Math.min(lo[0], qx), Math.min(lo[1], qy)]
            hi = [Math.max(hi[0], qx), Math.max(hi[1], qy)]
            any = true
        }
        if (!any) return
        var span = Math.max((hi[0] - lo[0]) / Math.max(120, width - 220), (hi[1] - lo[1]) / Math.max(120, height - 200))
        zoom = span > 0 ? Math.max(4, Math.min(17.3, Math.log(1 / (256 * span)) / Math.LN2)) : 17
        viewX = (lo[0] + hi[0]) / 2
        viewY = (lo[1] + hi[1]) / 2
    }

    property point zoomFocus
    property real animZoom: 0
    NumberAnimation { id: zoomAnim; target: map; property: "animZoom"; duration: 170; easing.type: Easing.OutCubic }
    onAnimZoomChanged: if (zoomAnim.running) applyZoom(zoomFocus.x, zoomFocus.y, animZoom)

    // Follow the selected vehicle. Until the operator moves the map, keep the fleet and the plan framed.
    property bool userMoved: false
    Timer { id: frameTimer; interval: 250; onTriggered: if (!map.userMoved && !map.follow) map.fitFleet() }
    Connections {
        target: Gcs.active
        function onPositionChanged() {
            if (map.follow && Gcs.active.hasPosition) map.centerOn(Gcs.active.lat, Gcs.active.lon)
        }
    }
    Connections {
        target: Gcs
        function onLinkChanged() { if (Gcs.linkState === "connecting") { map.userMoved = false; frameTimer.interval = 250 } }
    }
    Connections {
        target: Gcs.fleet
        function onCountChanged() { framePoll.restart() }
    }
    Connections {
        target: Gcs.mission
        function onChanged() { if (!map.userMoved) frameTimer.restart() }
    }
    Timer {   // positions arrive a moment after a vehicle is discovered
        id: framePoll
        interval: 400
        repeat: true
        property int tries: 0
        onRunningChanged: if (running) tries = 0
        onTriggered: {
            if (!map.userMoved && !map.follow) map.fitFleet()
            if (++tries >= 8) stop()
        }
    }

    // ---- layers ------------------------------------------------------------------------------
    TileLayer {
        id: tiles
        anchors.fill: parent
        viewX: map.viewX
        viewY: map.viewY
        zoom: map.zoom
        urlTemplate: map.styles[map.style].url
        filter: map.styles[map.style].filter
        maxNativeZoom: map.styles[map.style].maxZoom
        backgroundColor: Theme.mapBg
    }

    PinchArea {
        anchors.fill: parent
        property real startZoom: 0
        onPinchStarted: startZoom = map.zoom
        onPinchUpdated: (pinch) => { map.userMoved = true; map.applyZoom(pinch.center.x, pinch.center.y, startZoom + Math.log(pinch.scale) / Math.LN2) }

        MouseArea {
            id: gestures
            anchors.fill: parent
            hoverEnabled: true
            acceptedButtons: Qt.LeftButton
            cursorShape: map.tool === "pan" ? (pressed ? Qt.ClosedHandCursor : Qt.OpenHandCursor) : Qt.CrossCursor
            property real lastX: 0
            property real lastY: 0
            property real travelled: 0
            onPressed: (mouse) => { lastX = mouse.x; lastY = mouse.y; travelled = 0; zoomAnim.stop() }
            onPositionChanged: (mouse) => {
                map.cursorLat = map.latAt(mouse.y)
                map.cursorLon = map.lonAt(mouse.x)
                if (!pressed) return
                var dx = mouse.x - lastX, dy = mouse.y - lastY
                travelled += Math.abs(dx) + Math.abs(dy)
                if (travelled < 4) return
                map.follow = false
                map.userMoved = true
                map.viewX -= dx / map.worldSize
                map.viewY = Math.max(0.02, Math.min(0.98, map.viewY - dy / map.worldSize))
                lastX = mouse.x
                lastY = mouse.y
            }
            onReleased: (mouse) => {
                if (travelled >= 4) return
                var lat = map.latAt(mouse.y), lon = map.lonAt(mouse.x)
                if (map.tool === "waypoint") Gcs.mission.addWaypoint(lat, lon)
                else if (map.tool === "survey") Gcs.mission.addSurveyVertex(lat, lon)
                else if (map.tool === "goto") { Gcs.flyTo(lat, lon); map.tool = "pan" }
            }
            onDoubleClicked: (mouse) => { if (map.tool === "pan") { map.userMoved = true; map.zoomTo(mouse.x, mouse.y, map.zoom + 1) } }
            onWheel: (wheel) => {
                map.userMoved = true
                var target = (zoomAnim.running ? zoomAnim.to : map.zoom) + wheel.angleDelta.y / 240
                map.zoomTo(wheel.x, wheel.y, target)
            }
            onExited: { map.cursorLat = NaN; map.cursorLon = NaN }
        }
    }

    // ---- planned mission -----------------------------------------------------------------------
    PolylineItem {
        anchors.fill: parent
        points: Gcs.mission.surveyPolygon
        closed: true
        color: Theme.warn
        fillColor: Theme.alpha(Theme.warn, 0.10)
        lineWidth: 1.5
        dashLength: 7
        viewX: map.viewX; viewY: map.viewY; worldSize: map.worldSize
    }
    PolylineItem {   // dark casing, so the route reads on light and dark maps alike
        anchors.fill: parent
        points: Gcs.mission.path
        color: Theme.alpha(Theme.bg, 0.55)
        lineWidth: 4
        viewX: map.viewX; viewY: map.viewY; worldSize: map.worldSize
    }
    PolylineItem {
        anchors.fill: parent
        points: Gcs.mission.path
        color: Theme.alpha(Theme.white, 0.92)
        lineWidth: 1.8
        dashLength: Gcs.mission.dirty ? 8 : 0      // dashed until it is on the vehicle
        viewX: map.viewX; viewY: map.viewY; worldSize: map.worldSize
    }

    // ---- mission waypoints (draggable) ---------------------------------------------------------
    Repeater {
        model: Gcs.mission
        Rectangle {
            id: wp
            required property int index
            required property bool hasLocation
            required property real lat
            required property real lon
            required property string label
            visible: hasLocation
            x: map.sx(lon) - width / 2
            y: map.sy(lat) - height / 2
            width: 20; height: 20; radius: 10
            color: wpArea.pressed ? Theme.accent : Theme.alpha(Theme.bg, 0.9)
            border.width: 1.5
            border.color: Theme.alpha(Theme.white, 0.9)
            TText {
                anchors.centerIn: parent
                text: wp.label
                font.pixelSize: 10
                font.weight: Font.DemiBold
                color: wpArea.pressed ? "#04121b" : Theme.text
            }
            MouseArea {
                id: wpArea
                anchors.fill: parent
                anchors.margins: -5
                cursorShape: Qt.SizeAllCursor
                onPositionChanged: (mouse) => {
                    if (!pressed) return
                    var p = mapToItem(map, mouse.x, mouse.y)
                    Gcs.mission.moveWaypoint(wp.index, map.latAt(p.y), map.lonAt(p.x))
                }
            }
        }
    }
    Repeater {   // survey polygon corners (draggable)
        model: Gcs.mission.surveyPolygon.length
        Rectangle {
            id: corner
            required property int index
            readonly property point geo: index < Gcs.mission.surveyPolygon.length ? Gcs.mission.surveyPolygon[index] : Qt.point(0, 0)
            x: map.sx(geo.x) - 6
            y: map.sy(geo.y) - 6
            width: 12; height: 12
            rotation: 45
            color: cornerArea.pressed ? Theme.warn : Theme.bg
            border.width: 1.5
            border.color: Theme.warn
            MouseArea {
                id: cornerArea
                anchors.fill: parent
                anchors.margins: -7
                cursorShape: Qt.SizeAllCursor
                onPositionChanged: (mouse) => {
                    if (!pressed) return
                    var p = mapToItem(map, mouse.x, mouse.y)
                    Gcs.mission.moveSurveyVertex(corner.index, map.latAt(p.y), map.lonAt(p.x))
                }
            }
        }
    }

    // ---- vehicles: trail, home, guided target, marker ------------------------------------------
    Repeater {
        model: Gcs.fleet
        Item {
            id: craft
            required property var vehicle
            property bool placed: false
            anchors.fill: parent

            Connections {   // frame a vehicle the moment it first reports a real position
                target: craft.vehicle
                function onPositionChanged() {
                    if (craft.placed || !craft.vehicle.hasPosition) return
                    craft.placed = true
                    if (!map.userMoved) frameTimer.restart()
                }
                function onTargetChanged() { if (!map.userMoved) frameTimer.restart() }
            }

            PolylineItem {
                anchors.fill: parent
                points: craft.vehicle.trail
                color: Theme.alpha(Theme.bg, 0.5)
                lineWidth: 4.6
                viewX: map.viewX; viewY: map.viewY; worldSize: map.worldSize
            }
            PolylineItem {
                anchors.fill: parent
                points: craft.vehicle.trail
                color: craft.vehicle.color
                lineWidth: 2.4
                viewX: map.viewX; viewY: map.viewY; worldSize: map.worldSize
            }
            Rectangle {   // home
                visible: craft.vehicle.hasHome
                x: map.sx(craft.vehicle.homeLon) - 9
                y: map.sy(craft.vehicle.homeLat) - 9
                width: 18; height: 18; radius: 9
                color: Theme.alpha(Theme.bg, 0.85)
                border.width: 1.5
                border.color: craft.vehicle.color
                TText { anchors.centerIn: parent; text: "H"; font.pixelSize: 10; font.weight: Font.DemiBold; color: craft.vehicle.color }
            }
            Item {        // guided target
                visible: craft.vehicle.hasTarget
                x: map.sx(craft.vehicle.targetLon)
                y: map.sy(craft.vehicle.targetLat)
                Rectangle { x: -8; y: -8; width: 16; height: 16; radius: 8; color: "transparent"; border.width: 1.5; border.color: craft.vehicle.color }
                Rectangle { x: -2; y: -2; width: 4; height: 4; radius: 2; color: craft.vehicle.color }
            }
            MapMarker {
                visible: craft.vehicle.hasPosition
                x: map.sx(craft.vehicle.lon)
                y: map.sy(craft.vehicle.lat)
                z: selected ? 2 : 1
                vehicle: craft.vehicle
                selected: Gcs.active === craft.vehicle
                onPicked: Gcs.select(craft.vehicle.sysid)
            }
        }
    }

    // ---- controls ------------------------------------------------------------------------------
    Rectangle {   // tools
        id: toolbar
        x: 12; y: 12
        width: toolColumn.implicitWidth + 8
        height: toolColumn.implicitHeight + 8
        radius: Theme.radius + 2
        color: Theme.alpha(Theme.surface, 0.92)
        border.width: 1
        border.color: Theme.border
        MouseArea { anchors.fill: parent }   // do not let clicks fall through to the map
        Column {
            id: toolColumn
            anchors.centerIn: parent
            spacing: 4
            Repeater {
                model: [
                    { "tool": "pan", "icon": "move", "text": "Pan" },
                    { "tool": "waypoint", "icon": "pin", "text": "Waypoint" },
                    { "tool": "survey", "icon": "polygon", "text": "Survey area" },
                    { "tool": "goto", "icon": "send", "text": "Fly here" }
                ]
                TButton {
                    required property var modelData
                    width: map.compact ? 34 : 122
                    kind: "ghost"
                    icon: modelData.icon
                    text: map.compact ? "" : modelData.text
                    checked: map.tool === modelData.tool
                    enabled: modelData.tool !== "goto" || (Gcs.canCommand && Gcs.active !== null && Gcs.active.flying)
                    onClicked: map.tool = modelData.tool
                }
            }
        }
    }
    Rectangle {   // hint for the active tool
        visible: map.tool !== "pan"
        anchors.horizontalCenter: parent.horizontalCenter
        y: map.compact ? toolbar.y + toolbar.height + 8 : 12
        width: Math.min(hint.implicitWidth + 24, parent.width - 24)
        height: 30
        radius: 15
        color: Theme.alpha(Theme.surface, 0.92)
        border.width: 1
        border.color: Theme.alpha(Theme.accent, 0.5)
        TText {
            id: hint
            anchors.centerIn: parent
            width: Math.min(implicitWidth, parent.width - 20)
            font.pixelSize: 12
            text: map.tool === "waypoint" ? "Click the map to add waypoints. Drag a waypoint to move it."
                : map.tool === "survey" ? "Click to outline the area, then Generate survey in the Mission tab."
                : "Click where " + (Gcs.active ? Gcs.active.callsign : "the vehicle") + " should fly."
        }
    }
    Rectangle {   // view controls
        anchors.right: parent.right
        anchors.rightMargin: 12
        y: 12
        width: viewColumn.implicitWidth + 8
        height: viewColumn.implicitHeight + 8
        radius: Theme.radius + 2
        color: Theme.alpha(Theme.surface, 0.92)
        border.width: 1
        border.color: Theme.border
        MouseArea { anchors.fill: parent }
        Column {
            id: viewColumn
            anchors.centerIn: parent
            spacing: 4
            TButton { width: 34; kind: "ghost"; icon: "plus"; onClicked: { map.userMoved = true; map.zoomTo(map.width / 2, map.height / 2, map.zoom + 1) } }
            TButton { width: 34; kind: "ghost"; icon: "minus"; onClicked: { map.userMoved = true; map.zoomTo(map.width / 2, map.height / 2, map.zoom - 1) } }
            TButton { width: 34; kind: "ghost"; icon: "fit"; onClicked: { map.follow = false; map.userMoved = false; map.fitFleet() } }
            TButton {
                width: 34; kind: "ghost"; icon: "target"; checked: map.follow
                onClicked: {
                    map.follow = !map.follow
                    if (map.follow && Gcs.active && Gcs.active.hasPosition) map.centerOn(Gcs.active.lat, Gcs.active.lon)
                }
            }
            TButton {
                width: 34; kind: "ghost"; icon: "layers"
                onClicked: map.style = map.styleOrder[(map.styleOrder.indexOf(map.style) + 1) % map.styleOrder.length]
            }
        }
    }

    // ---- replay transport ----------------------------------------------------------------------
    Rectangle {
        visible: Gcs.linkKind === "replay"
        anchors.horizontalCenter: parent.horizontalCenter
        anchors.bottom: parent.bottom
        anchors.bottomMargin: 34
        width: Math.min(parent.width - 24, 520)
        height: 44
        radius: Theme.radius + 2
        color: Theme.alpha(Theme.surface, 0.94)
        border.width: 1
        border.color: Theme.border
        MouseArea { anchors.fill: parent }
        Row {
            id: transport
            anchors.left: parent.left
            anchors.leftMargin: 8
            anchors.verticalCenter: parent.verticalCenter
            spacing: 4
            TButton { width: 30; compact: true; kind: "ghost"; icon: Gcs.replayPaused ? "play" : "pause"; onClicked: Gcs.toggleReplayPause() }
            TButton { width: 30; compact: true; kind: "ghost"; icon: "restart"; onClicked: Gcs.restartReplay() }
            Repeater {
                model: [1, 4, 16]
                TButton {
                    required property int modelData
                    compact: true; kind: "ghost"
                    text: modelData + "×"
                    checked: Gcs.replaySpeed === modelData
                    onClicked: Gcs.setReplaySpeed(modelData)
                }
            }
        }
        Rectangle {
            id: track
            anchors.left: transport.right
            anchors.leftMargin: 10
            anchors.right: time.left
            anchors.rightMargin: 10
            anchors.verticalCenter: parent.verticalCenter
            height: 4
            radius: 2
            color: Theme.surface3
            Rectangle { width: parent.width * Gcs.replayPosition; height: parent.height; radius: 2; color: Theme.accent }
        }
        TText {
            id: time
            anchors.right: parent.right
            anchors.rightMargin: 12
            anchors.verticalCenter: parent.verticalCenter
            text: Theme.clock(Gcs.replaySeconds) + " / " + Theme.clock(Gcs.replayDuration)
            color: Theme.textMuted
            font.pixelSize: 12
        }
    }

    // ---- footer: cursor position, scale, attribution -------------------------------------------
    Rectangle {
        anchors.left: parent.left
        anchors.bottom: parent.bottom
        anchors.margins: 8
        width: footer.implicitWidth + 16
        height: 22
        radius: 4
        color: Theme.alpha(Theme.bg, 0.78)
        Row {
            id: footer
            anchors.centerIn: parent
            spacing: 10
            Item {   // scale bar: a round number of metres, about 80 px wide
                id: scaleBar
                readonly property real metresPerPixel: 40075016.7 * Math.cos(map.latAt(map.height / 2) * Math.PI / 180) / map.worldSize
                readonly property real metres: {
                    var raw = metresPerPixel * 80, mag = Math.pow(10, Math.floor(Math.log(raw) / Math.LN10)), f = raw / mag
                    return (f >= 5 ? 5 : (f >= 2 ? 2 : 1)) * mag
                }
                width: metres / metresPerPixel
                height: 12
                anchors.verticalCenter: parent.verticalCenter
                Rectangle { anchors.bottom: parent.bottom; width: parent.width; height: 1.5; color: Theme.textMuted }
                Rectangle { anchors.bottom: parent.bottom; width: 1.5; height: 5; color: Theme.textMuted }
                Rectangle { anchors.bottom: parent.bottom; anchors.right: parent.right; width: 1.5; height: 5; color: Theme.textMuted }
            }
            TText { text: Theme.distance(scaleBar.metres); color: Theme.textMuted; font.pixelSize: 11; anchors.verticalCenter: parent.verticalCenter }
            TText {
                visible: !map.compact && !isNaN(map.cursorLat)
                text: Theme.fixed(map.cursorLat, 6) + ", " + Theme.fixed(map.cursorLon, 6)
                color: Theme.textMuted; font.pixelSize: 11
                anchors.verticalCenter: parent.verticalCenter
            }
        }
    }
    Rectangle {
        anchors.right: parent.right
        anchors.bottom: parent.bottom
        anchors.margins: 8
        width: credit.implicitWidth + 12
        height: 22
        radius: 4
        color: Theme.alpha(Theme.bg, 0.78)
        TText {
            id: credit
            anchors.centerIn: parent
            text: (map.compact ? "" : map.styles[map.style].label + "  ·  ") + map.styles[map.style].credit
            color: Theme.textMuted
            font.pixelSize: 10
        }
    }
}
