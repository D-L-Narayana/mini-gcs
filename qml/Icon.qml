import QtQuick
import QtQuick.Shapes

Item {
    id: root
    property string name
    property color color: Theme.text
    property real size: 16
    property real stroke: 1.6     // in screen pixels, whatever the size
    property bool filled: false
    implicitWidth: size
    implicitHeight: size

    Shape {
        width: 24
        height: 24
        scale: root.size / 24
        transformOrigin: Item.TopLeft
        preferredRendererType: Shape.CurveRenderer
        ShapePath {
            strokeColor: root.color
            strokeWidth: root.stroke * 24 / root.size
            fillColor: root.filled ? root.color : "transparent"
            capStyle: ShapePath.RoundCap
            joinStyle: ShapePath.RoundJoin
            PathSvg { path: Theme.icons[root.name] || "" }
        }
    }
}
