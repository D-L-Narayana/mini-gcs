import QtQuick

Rectangle {
    id: root
    property string label
    property string value
    property string unit
    property string note
    property color tone: Theme.text

    implicitHeight: 54
    radius: Theme.radius
    color: Theme.surface2
    border.width: 1
    border.color: Theme.border

    TText {
        x: 10; y: 7
        text: root.label
        color: Theme.textFaint
        font.pixelSize: 10
        font.weight: Font.Medium
        font.letterSpacing: 0.9
    }
    TText {
        anchors.right: parent.right; anchors.rightMargin: 10; y: 7
        text: root.note
        color: Theme.textMuted
        font.pixelSize: 10
    }
    Row {
        x: 10
        anchors.bottom: parent.bottom
        anchors.bottomMargin: 6
        spacing: 4
        TText { id: number; text: root.value; color: root.tone; font.pixelSize: 20; font.weight: Font.DemiBold }
        TText { text: root.unit; color: Theme.textMuted; font.pixelSize: 11; anchors.baseline: number.baseline }
    }
}
