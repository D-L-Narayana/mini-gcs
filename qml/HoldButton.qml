import QtQuick

// A command that changes what an aircraft is doing should not fire on a stray click:
// press and hold until the bar fills.
Item {
    id: root
    property string text
    property string icon
    property color tone: Theme.warn
    property int holdMs: 650
    property real progress: 0
    signal activated()

    implicitHeight: 38
    implicitWidth: 120
    opacity: enabled ? 1.0 : 0.45

    Rectangle {
        anchors.fill: parent
        radius: Theme.radius
        color: area.containsMouse ? Theme.surface3 : Theme.surface2
        border.width: 1
        border.color: Theme.alpha(root.tone, area.containsMouse || area.pressed ? 0.9 : 0.5)
        clip: true
        Rectangle {
            width: parent.width * root.progress
            height: parent.height
            radius: parent.radius
            color: Theme.alpha(root.tone, 0.32)
        }
    }
    Row {
        anchors.centerIn: parent
        spacing: 7
        Icon { visible: root.icon !== ""; name: root.icon; size: 15; color: root.tone; anchors.verticalCenter: parent.verticalCenter }
        TText { text: root.text; color: Theme.text; font.weight: Font.DemiBold; anchors.verticalCenter: parent.verticalCenter }
        TText { text: "HOLD"; color: Theme.textFaint; font.pixelSize: 9; font.letterSpacing: 0.8; anchors.verticalCenter: parent.verticalCenter }
    }
    NumberAnimation {
        id: fill
        target: root
        property: "progress"
        from: 0
        to: 1
        duration: root.holdMs
        onFinished: {
            root.progress = 0
            root.activated()
        }
    }
    MouseArea {
        id: area
        anchors.fill: parent
        hoverEnabled: true
        cursorShape: Qt.PointingHandCursor
        onPressed: fill.restart()
        onReleased: { fill.stop(); root.progress = 0 }
        onCanceled: { fill.stop(); root.progress = 0 }
    }
}
