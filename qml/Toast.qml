import QtQuick

// Short-lived operator feedback: the result of a command, or a warning from a vehicle.
Rectangle {
    id: root
    property int severity: 6
    function show(sev, text) {
        severity = sev
        label.text = text
        opacity = 1
        hide.restart()
    }

    width: Math.min(row.implicitWidth + 28, parent ? parent.width - 24 : 400)
    height: 34
    radius: 17
    color: Theme.alpha(Theme.surface, 0.94)
    border.width: 1
    border.color: Theme.alpha(Theme.severityColor(severity), 0.7)
    opacity: 0
    visible: opacity > 0
    Behavior on opacity { NumberAnimation { duration: 160 } }

    Row {
        id: row
        anchors.centerIn: parent
        spacing: 8
        Rectangle { width: 7; height: 7; radius: 3.5; color: Theme.severityColor(root.severity); anchors.verticalCenter: parent.verticalCenter }
        TText { id: label; width: Math.min(implicitWidth, root.parent ? root.parent.width - 70 : 360); font.weight: Font.Medium }
    }
    Timer { id: hide; interval: 3200; onTriggered: root.opacity = 0 }
}
