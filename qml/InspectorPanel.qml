pragma ComponentBehavior: Bound
import QtQuick

// MAVLink inspector: every (system, message) stream on the link with its live rate.
// The counters come from the engine's lock-free statistics table, sampled once a second.
Item {
    id: root
    Row {
        id: header
        x: 12; y: 14
        width: parent.width - 24
        TText { width: 34; text: "SYS"; color: Theme.textFaint; font.pixelSize: 10; font.weight: Font.Medium; font.letterSpacing: 0.9 }
        TText { width: parent.width - 34 - 64 - 70; text: Gcs.inspector.count + " STREAMS"; color: Theme.textFaint; font.pixelSize: 10; font.weight: Font.Medium; font.letterSpacing: 0.9 }
        TText { width: 64; text: "HZ"; horizontalAlignment: Text.AlignRight; color: Theme.textFaint; font.pixelSize: 10; font.weight: Font.Medium; font.letterSpacing: 0.9 }
        TText { width: 70; text: "COUNT"; horizontalAlignment: Text.AlignRight; color: Theme.textFaint; font.pixelSize: 10; font.weight: Font.Medium; font.letterSpacing: 0.9 }
    }
    ListView {
        id: list
        anchors.fill: parent
        anchors.topMargin: 36
        anchors.leftMargin: 12
        anchors.rightMargin: 12
        anchors.bottomMargin: 12
        clip: true
        model: Gcs.inspector
        boundsBehavior: Flickable.StopAtBounds
        ScrollMark { flick: list }
        delegate: Item {
            id: row
            required property int index
            required property int sysid
            required property int msgid
            required property string name
            required property real count
            required property real rate
            width: ListView.view.width
            height: 24
            Rectangle { anchors.fill: parent; radius: 3; color: row.index % 2 === 0 ? Theme.alpha(Theme.surface2, 0.7) : "transparent" }
            Rectangle {   // rate bar: 50 Hz fills the row
                height: parent.height; radius: 3
                width: parent.width * Math.min(1, row.rate / 50)
                color: Theme.alpha(Theme.accent, 0.10)
            }
            TText { x: 6; width: 28; anchors.verticalCenter: parent.verticalCenter; text: row.sysid; color: Theme.textMuted; font.pixelSize: 11 }
            TText {
                x: 34; width: parent.width - 34 - 64 - 70
                anchors.verticalCenter: parent.verticalCenter
                text: row.name
                font.pixelSize: 11
            }
            TText {
                anchors.right: parent.right; anchors.rightMargin: 70
                width: 64
                anchors.verticalCenter: parent.verticalCenter
                horizontalAlignment: Text.AlignRight
                text: Theme.fixed(row.rate, 1)
                color: row.rate > 0 ? Theme.accent : Theme.textFaint
                font.pixelSize: 11
            }
            TText {
                anchors.right: parent.right; anchors.rightMargin: 6
                width: 64
                anchors.verticalCenter: parent.verticalCenter
                horizontalAlignment: Text.AlignRight
                text: Theme.count(row.count)
                color: Theme.textMuted
                font.pixelSize: 11
            }
        }
    }
}
