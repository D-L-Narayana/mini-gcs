import QtQuick

Item {
    id: root
    property string text
    property string icon
    property string kind: "default"     // default | primary | danger | ghost
    property bool checked: false
    property bool compact: false
    property string tip
    signal clicked()

    readonly property color tone: kind === "danger" ? Theme.danger : Theme.accent
    readonly property color fg: !enabled ? Theme.textMuted
                              : (kind === "primary" ? "#04121b" : (checked || kind === "danger" ? tone : Theme.text))

    implicitHeight: compact ? 26 : 32
    implicitWidth: Math.max(implicitHeight, content.implicitWidth + (text !== "" ? 22 : 10))
    opacity: enabled ? 1.0 : 0.45

    Rectangle {
        anchors.fill: parent
        radius: Theme.radius
        color: root.kind === "primary" ? (area.pressed ? Qt.darker(Theme.accent, 1.2) : (area.containsMouse ? Qt.lighter(Theme.accent, 1.1) : Theme.accent))
             : root.checked ? Theme.alpha(root.tone, area.pressed ? 0.30 : 0.18)
             : area.pressed ? Theme.surface3
             : area.containsMouse ? Theme.surface2
             : (root.kind === "ghost" ? "transparent" : Theme.surface2)
        border.width: root.kind === "ghost" && !root.checked ? 0 : 1
        border.color: root.kind === "primary" ? "transparent"
                    : root.checked || root.kind === "danger" ? Theme.alpha(root.tone, 0.6)
                    : (area.containsMouse ? Theme.borderStrong : Theme.border)
    }
    Row {
        id: content
        anchors.centerIn: parent
        spacing: 6
        Icon {
            visible: root.icon !== ""
            name: root.icon
            size: root.compact ? 14 : 15
            color: root.fg
            anchors.verticalCenter: parent.verticalCenter
        }
        TText {
            visible: root.text !== ""
            text: root.text
            color: root.fg
            font.weight: Font.Medium
            font.pixelSize: root.compact ? 12 : 13
            anchors.verticalCenter: parent.verticalCenter
        }
    }
    MouseArea {
        id: area
        anchors.fill: parent
        hoverEnabled: true
        cursorShape: Qt.PointingHandCursor
        onClicked: root.clicked()
    }
}
