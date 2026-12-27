import QtQuick

// Link state and the health of the telemetry pipeline, always in view.
Rectangle {
    id: root
    property bool compact: false
    implicitHeight: 46
    color: Theme.surface

    readonly property color linkColor: Gcs.linkState === "online" ? Theme.ok
                                     : Gcs.linkState === "connecting" ? Theme.warn
                                     : Gcs.linkState === "error" ? Theme.danger : Theme.textFaint
    readonly property string linkName: Gcs.linkKind === "sim" ? "SIMULATOR" : Gcs.linkKind === "replay" ? "LOG REPLAY"
                                     : Gcs.linkKind === "udp" ? "UDP" : Gcs.linkKind === "tcp" ? "TCP" : "NO LINK"

    Rectangle { anchors.bottom: parent.bottom; width: parent.width; height: 1; color: Theme.border }

    Row {
        id: brand
        x: 14
        anchors.verticalCenter: parent.verticalCenter
        spacing: 9
        Item {   // mark: a heading arrow inside a ring
            width: 22; height: 22
            anchors.verticalCenter: parent.verticalCenter
            Rectangle { anchors.fill: parent; radius: 11; color: "transparent"; border.width: 1.5; border.color: Theme.accent }
            Icon { anchors.centerIn: parent; name: "send"; size: 11; color: Theme.accent; stroke: 1.5 }
        }
        TText {
            text: "MINI GCS"
            font.pixelSize: 13
            font.weight: Font.DemiBold
            font.letterSpacing: 1.6
            anchors.verticalCenter: parent.verticalCenter
        }
    }

    Rectangle {   // link chip
        id: chip
        anchors.left: brand.right
        anchors.leftMargin: 16
        anchors.verticalCenter: parent.verticalCenter
        width: chipRow.implicitWidth + 20
        height: 26
        radius: 13
        color: Theme.alpha(root.linkColor, 0.12)
        border.width: 1
        border.color: Theme.alpha(root.linkColor, 0.45)
        Row {
            id: chipRow
            anchors.centerIn: parent
            spacing: 7
            Rectangle {
                width: 7; height: 7; radius: 3.5
                color: root.linkColor
                anchors.verticalCenter: parent.verticalCenter
                SequentialAnimation on opacity {
                    running: Gcs.linkState === "connecting"
                    loops: Animation.Infinite
                    alwaysRunToEnd: true
                    NumberAnimation { to: 0.25; duration: 450 }
                    NumberAnimation { to: 1.0; duration: 450 }
                }
            }
            TText {
                text: root.linkName + (Gcs.linkKind !== "" ? "  ·  " + Gcs.linkState.toUpperCase() : "")
                color: root.linkColor
                font.pixelSize: 11
                font.weight: Font.DemiBold
                font.letterSpacing: 0.7
                anchors.verticalCenter: parent.verticalCenter
            }
        }
    }
    TText {
        visible: !root.compact
        anchors.left: chip.right
        anchors.leftMargin: 12
        anchors.right: stats.left
        anchors.rightMargin: 12
        anchors.verticalCenter: parent.verticalCenter
        text: Gcs.linkDetail
        color: Theme.textFaint
        font.pixelSize: 11
    }

    Row {
        id: stats
        anchors.right: parent.right
        anchors.rightMargin: 14
        anchors.verticalCenter: parent.verticalCenter
        spacing: 18

        component Stat: Column {
            property string label
            property string value
            property color tone: Theme.text
            spacing: 1
            TText { text: parent.label; color: Theme.textFaint; font.pixelSize: 9; font.weight: Font.Medium; font.letterSpacing: 0.8 }
            TText { text: parent.value; color: parent.tone; font.pixelSize: 12; font.weight: Font.Medium }
        }
        Stat { label: "RX"; value: Theme.fixed(Gcs.frameRate, 0) + " msg/s" }
        Stat {
            visible: !root.compact
            label: "PIPELINE p50 / p99"
            value: Gcs.latencyP50 < 0 ? "-" : Theme.fixed(Gcs.latencyP50, 0) + " / " + Theme.fixed(Gcs.latencyP99, 0) + " µs"
        }
        Stat { visible: !root.compact; label: "CRC ERR"; value: Theme.count(Gcs.crcErrors); tone: Gcs.crcErrors > 0 ? Theme.warn : Theme.text }
        Stat { visible: !root.compact; label: "DROPPED"; value: Theme.count(Gcs.droppedChunks); tone: Gcs.droppedChunks > 0 ? Theme.warn : Theme.text }
        Stat { visible: !root.compact; label: "VEHICLES"; value: Gcs.fleet.count.toString() }
        Row {
            visible: Gcs.recordingPath !== ""
            spacing: 6
            anchors.verticalCenter: parent.verticalCenter
            Rectangle { width: 8; height: 8; radius: 4; color: Theme.danger; anchors.verticalCenter: parent.verticalCenter }
            TText { text: "REC"; color: Theme.danger; font.pixelSize: 11; font.weight: Font.DemiBold; font.letterSpacing: 0.8 }
        }
    }
}
