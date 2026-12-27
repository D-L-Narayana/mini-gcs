pragma ComponentBehavior: Bound
import QtQuick

// The fleet at a glance. One card per vehicle; click to make it the vehicle commands go to.
ListView {
    id: root
    property bool horizontal: false
    orientation: horizontal ? ListView.Horizontal : ListView.Vertical
    spacing: 6
    clip: true
    interactive: horizontal ? contentWidth > width : contentHeight > height
    implicitHeight: horizontal ? 46 : contentHeight
    model: Gcs.fleet

    delegate: Rectangle {
        id: card
        required property var vehicle
        readonly property bool selected: Gcs.active === vehicle
        width: root.horizontal ? 148 : root.width
        height: root.horizontal ? 46 : 62
        radius: Theme.radius
        color: selected ? Theme.surface3 : (hover.containsMouse ? Theme.surface2 : Theme.alpha(Theme.surface2, root.horizontal ? 0.92 : 0.6))
        border.width: 1
        border.color: selected ? Theme.alpha(card.vehicle.color, 0.85) : Theme.border

        Rectangle {   // fleet colour
            x: 1; y: 8
            width: 3; height: parent.height - 16; radius: 1.5
            color: card.vehicle.color
        }
        TText {
            id: callsign
            x: 13; y: root.horizontal ? 6 : 9
            text: card.vehicle.callsign
            font.pixelSize: 13
            font.weight: Font.DemiBold
        }
        TText {
            visible: !root.horizontal
            anchors.left: callsign.right; anchors.leftMargin: 7
            anchors.baseline: callsign.baseline
            text: card.vehicle.typeName + " · ID " + card.vehicle.sysid
            color: Theme.textFaint
            font.pixelSize: 11
        }
        Rectangle {   // state
            anchors.right: parent.right; anchors.rightMargin: 9
            y: root.horizontal ? 7 : 9
            width: stateText.implicitWidth + 12
            height: 17
            radius: 8.5
            color: Theme.alpha(Theme.stateColor(card.vehicle), 0.16)
            TText {
                id: stateText
                anchors.centerIn: parent
                text: root.horizontal ? card.vehicle.modeName : card.vehicle.stateText
                color: Theme.stateColor(card.vehicle)
                font.pixelSize: 9
                font.weight: Font.DemiBold
                font.letterSpacing: 0.6
            }
        }
        Row {
            x: 13
            anchors.bottom: parent.bottom
            anchors.bottomMargin: root.horizontal ? 6 : 9
            spacing: 10
            TText { visible: !root.horizontal; text: card.vehicle.modeName; color: Theme.accent; font.pixelSize: 11; font.weight: Font.Medium }
            TText { text: Theme.fixed(card.vehicle.altRel, 0) + " m"; color: Theme.textMuted; font.pixelSize: 11 }
            TText { text: Theme.fixed(card.vehicle.groundSpeed, 1) + " m/s"; color: Theme.textMuted; font.pixelSize: 11 }
        }
        Row {   // battery
            anchors.right: parent.right; anchors.rightMargin: 9
            anchors.bottom: parent.bottom
            anchors.bottomMargin: root.horizontal ? 6 : 9
            spacing: 5
            Rectangle {
                visible: !root.horizontal
                width: 30; height: 5; radius: 2.5
                color: Theme.surface
                anchors.verticalCenter: parent.verticalCenter
                Rectangle {
                    width: parent.width * Math.max(0, Math.min(100, card.vehicle.batteryPct)) / 100
                    height: parent.height; radius: 2.5
                    color: Theme.batteryColor(card.vehicle.batteryPct)
                }
            }
            TText {
                text: card.vehicle.batteryPct >= 0 ? card.vehicle.batteryPct + "%" : "-"
                color: Theme.batteryColor(card.vehicle.batteryPct)
                font.pixelSize: 11
            }
        }
        MouseArea {
            id: hover
            anchors.fill: parent
            hoverEnabled: true
            cursorShape: Qt.PointingHandCursor
            onClicked: Gcs.select(card.vehicle.sysid)
        }
    }
}
