import QtQuick
import QtQuick.Shapes

// A vehicle on the map: heading glyph, selection ring and a small data label.
Item {
    id: root
    property var vehicle
    property bool selected: false
    signal picked()
    width: 0
    height: 0

    Rectangle {   // selection ring
        visible: root.selected
        anchors.centerIn: parent
        width: 44; height: 44; radius: 22
        color: Theme.alpha(root.vehicle.color, 0.10)
        border.width: 1.5
        border.color: Theme.alpha(root.vehicle.color, 0.9)
    }
    Item {
        rotation: root.vehicle.heading
        opacity: root.vehicle.online ? 1.0 : 0.45
        Shape {
            preferredRendererType: Shape.CurveRenderer
            ShapePath {
                strokeColor: "#05080b"
                strokeWidth: 1.5
                fillColor: root.vehicle.color
                joinStyle: ShapePath.RoundJoin
                PathSvg {
                    path: root.vehicle.isCopter
                          ? "M0 -14 L10 11 L0 6 L-10 11 Z"
                          : "M0 -15 L2.2 -5 L14 2.5 L14 5.5 L2.2 2.5 L1.6 9.5 L5.5 12.5 L5.5 14.5 L0 13 L-5.5 14.5 L-5.5 12.5 L-1.6 9.5 L-2.2 2.5 L-14 5.5 L-14 2.5 L-2.2 -5 Z"
                }
            }
        }
    }
    Rectangle {   // label
        x: 20
        y: -height / 2
        width: labelRow.implicitWidth + 12
        height: 20
        radius: 4
        color: Theme.alpha(Theme.bg, 0.86)
        border.width: 1
        border.color: root.selected ? Theme.alpha(root.vehicle.color, 0.8) : Theme.border
        Row {
            id: labelRow
            anchors.centerIn: parent
            spacing: 6
            TText { text: root.vehicle.callsign; color: root.vehicle.color; font.pixelSize: 11; font.weight: Font.DemiBold }
            TText { text: Theme.fixed(root.vehicle.altRel, 0) + " m"; font.pixelSize: 11 }
            TText { text: Theme.fixed(root.vehicle.groundSpeed, 1) + " m/s"; color: Theme.textMuted; font.pixelSize: 11 }
        }
    }
    MouseArea {
        x: -18; y: -18; width: 36; height: 36
        cursorShape: Qt.PointingHandCursor
        onClicked: root.picked()
    }
}
