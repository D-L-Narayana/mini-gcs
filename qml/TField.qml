import QtQuick

Rectangle {
    id: root
    property alias text: input.text
    property string suffix
    property alias validator: input.validator
    property alias inputMethodHints: input.inputMethodHints
    signal edited()

    implicitWidth: 96
    implicitHeight: 30
    radius: Theme.radius
    color: Theme.bg
    border.width: 1
    border.color: input.activeFocus ? Theme.accent : Theme.border

    TextInput {
        id: input
        anchors.fill: parent
        anchors.leftMargin: 9
        anchors.rightMargin: unit.visible ? unit.implicitWidth + 14 : 9
        verticalAlignment: TextInput.AlignVCenter
        color: Theme.text
        font.family: Theme.family
        font.pixelSize: 13
        selectByMouse: true
        selectionColor: Theme.alpha(Theme.accent, 0.4)
        selectedTextColor: Theme.text
        clip: true
        onEditingFinished: root.edited()
    }
    TText {
        id: unit
        visible: root.suffix !== ""
        text: root.suffix
        color: Theme.textFaint
        font.pixelSize: 12
        anchors.right: parent.right
        anchors.rightMargin: 9
        anchors.verticalCenter: parent.verticalCenter
    }
}
