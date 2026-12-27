import QtQuick
import QtQuick.Window

// Two layouts over the same components:
//   wide   (>= 1100 px)  fleet + instruments | map | tabbed work area
//   narrow               map with the fleet as chips, tabbed work area below (instruments are a tab)
Window {
    id: window
    property string startTab: ""
    property string startMap: ""
    property alias tab: side.current          // also driven by the capture options in main.cpp
    property alias mapStyle: map.style
    readonly property bool wide: width >= 1100
    readonly property bool compact: width < 700

    width: 1440
    height: 900
    minimumWidth: 340
    minimumHeight: 520
    visible: true
    color: Theme.bg
    title: "mini-gcs" + (Gcs.active ? " · " + Gcs.active.callsign + " " + Gcs.active.modeName : "")

    Component.onCompleted: {
        if (startTab !== "") side.current = startTab
        if (startMap !== "") map.style = startMap
    }
    Connections {
        target: Gcs
        function onToast(severity, text) { toast.show(severity, text) }
    }

    TopBar {
        id: top
        width: parent.width
        compact: !window.wide
    }

    Rectangle {   // left column (wide layout only)
        id: left
        visible: window.wide
        anchors.top: top.bottom
        anchors.bottom: parent.bottom
        width: window.wide ? 312 : 0
        color: Theme.surface
        Rectangle { anchors.right: parent.right; width: 1; height: parent.height; color: Theme.border }

        Flickable {
            id: leftScroll
            anchors.fill: parent
            anchors.rightMargin: 1
            contentHeight: leftColumn.implicitHeight + 24
            clip: true
            boundsBehavior: Flickable.StopAtBounds
            ScrollMark { flick: leftScroll }
            Column {
                id: leftColumn
                x: 12; y: 12
                width: leftScroll.width - 24
                spacing: 10
                TText {
                    text: "FLEET  ·  " + Gcs.fleet.count
                    color: Theme.textFaint
                    font.pixelSize: 10
                    font.weight: Font.Medium
                    font.letterSpacing: 0.9
                }
                FleetStrip { width: parent.width; height: contentHeight; interactive: false }
                TText {
                    visible: Gcs.fleet.count === 0
                    width: parent.width
                    wrapMode: Text.WordWrap
                    elide: Text.ElideNone
                    text: Gcs.linkKind === "" ? "No link. Open the Link tab to connect." : "Waiting for a heartbeat…"
                    color: Theme.textMuted
                    font.pixelSize: 12
                }
                Item { width: 1; height: 2 }
                TText {
                    text: "INSTRUMENTS" + (Gcs.active ? "  ·  " + Gcs.active.callsign : "")
                    color: Theme.textFaint
                    font.pixelSize: 10
                    font.weight: Font.Medium
                    font.letterSpacing: 0.9
                }
                Loader {
                    width: parent.width
                    active: window.wide
                    sourceComponent: Hud {}
                }
            }
        }
    }

    MapPanel {
        id: map
        anchors.top: top.bottom
        anchors.left: left.right
        anchors.right: window.wide ? side.left : parent.right
        height: window.wide ? parent.height - top.height : Math.round((parent.height - top.height) * 0.46)
        compact: !window.wide

        FleetStrip {   // narrow layout: the fleet as chips along the bottom of the map
            visible: !window.wide && Gcs.fleet.count > 0
            horizontal: true
            anchors.left: parent.left
            anchors.right: parent.right
            anchors.bottom: parent.bottom
            anchors.leftMargin: 8
            anchors.rightMargin: 8
            anchors.bottomMargin: 36
            height: 46
        }
        Toast {
            id: toast
            anchors.horizontalCenter: parent.horizontalCenter
            y: window.wide ? 52 : 56
            z: 10
        }
    }

    SidePanel {
        id: side
        withFlight: !window.wide
        current: window.wide ? "actions" : "flight"
        anchors.right: parent.right
        anchors.bottom: parent.bottom
        anchors.top: window.wide ? top.bottom : map.bottom
        width: window.wide ? 360 : parent.width
        Rectangle { visible: window.wide; width: 1; height: parent.height; color: Theme.border }
        Rectangle { visible: !window.wide; width: parent.width; height: 1; color: Theme.border }
    }
}
