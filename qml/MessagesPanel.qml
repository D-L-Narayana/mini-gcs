pragma ComponentBehavior: Bound
import QtQuick

// Everything the vehicles and the ground station said, newest first.
Item {
    id: root
    TText {
        id: heading
        x: 12; y: 14
        text: Gcs.log.count + " MESSAGES"
        color: Theme.textFaint
        font.pixelSize: 10
        font.weight: Font.Medium
        font.letterSpacing: 0.9
    }
    TButton {
        anchors.right: parent.right; anchors.rightMargin: 12
        y: 8
        compact: true
        kind: "ghost"
        text: "Clear"
        enabled: Gcs.log.count > 0
        onClicked: Gcs.log.clear()
    }
    ListView {
        id: list
        anchors.fill: parent
        anchors.topMargin: 40
        anchors.leftMargin: 12
        anchors.rightMargin: 12
        anchors.bottomMargin: 12
        clip: true
        spacing: 2
        model: Gcs.log
        boundsBehavior: Flickable.StopAtBounds
        ScrollMark { flick: list }
        delegate: Item {
            id: entry
            required property string time
            required property int severity
            required property string source
            required property string text
            required property string sourceColor
            width: ListView.view.width
            height: Math.max(22, message.implicitHeight + 8)
            Rectangle {
                anchors.fill: parent
                radius: 4
                color: entry.severity <= 4 ? Theme.alpha(Theme.severityColor(entry.severity), 0.09) : "transparent"
            }
            TText { x: 6; y: 4; text: entry.time; color: Theme.textFaint; font.pixelSize: 11 }
            TText {
                x: 62; y: 4
                width: 58
                text: entry.source
                color: entry.sourceColor !== "" ? entry.sourceColor : Theme.textMuted
                font.pixelSize: 11
                font.weight: Font.DemiBold
            }
            TText {
                id: message
                x: 124; y: 4
                width: parent.width - 130
                text: entry.text
                wrapMode: Text.Wrap
                elide: Text.ElideNone
                color: entry.severity <= 4 ? Theme.severityColor(entry.severity) : Theme.text
                font.pixelSize: 12
            }
        }
    }
}
