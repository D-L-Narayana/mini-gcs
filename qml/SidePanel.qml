pragma ComponentBehavior: Bound
import QtQuick
import QtQuick.Layouts

// Tabbed work area. In the narrow layout it also hosts the instruments.
Rectangle {
    id: root
    property bool withFlight: false     // narrow layout: add a Flight tab with the HUD
    property string current: "actions"
    color: Theme.surface

    readonly property var tabs: {
        var list = [
            { "key": "actions", "icon": "sliders", "text": "Actions" },
            { "key": "mission", "icon": "route", "text": "Mission" },
            { "key": "messages", "icon": "list", "text": "Messages" },
            { "key": "inspector", "icon": "activity", "text": "Inspector" },
            { "key": "link", "icon": "plug", "text": "Link" }
        ]
        if (withFlight) list.unshift({ "key": "flight", "icon": "gauge", "text": "Flight" })
        return list
    }
    function indexOf(key) {
        for (var i = 0; i < tabs.length; ++i) if (tabs[i].key === key) return i
        return 0
    }
    onWithFlightChanged: if (!withFlight && current === "flight") current = "actions"

    Row {
        id: bar
        width: parent.width
        height: 44
        Repeater {
            model: root.tabs
            Item {
                id: tab
                required property var modelData
                readonly property bool active: root.current === modelData.key
                width: bar.width / root.tabs.length
                height: bar.height
                Column {
                    anchors.centerIn: parent
                    spacing: 3
                    Icon {
                        anchors.horizontalCenter: parent.horizontalCenter
                        name: tab.modelData.icon
                        size: 15
                        color: tab.active ? Theme.accent : (tabArea.containsMouse ? Theme.text : Theme.textMuted)
                    }
                    TText {
                        anchors.horizontalCenter: parent.horizontalCenter
                        text: tab.modelData.text
                        font.pixelSize: 10
                        font.weight: Font.Medium
                        color: tab.active ? Theme.text : Theme.textMuted
                    }
                }
                Rectangle {
                    visible: tab.active
                    anchors.bottom: parent.bottom
                    x: 10
                    width: parent.width - 20
                    height: 2
                    radius: 1
                    color: Theme.accent
                }
                MouseArea {
                    id: tabArea
                    anchors.fill: parent
                    hoverEnabled: true
                    cursorShape: Qt.PointingHandCursor
                    onClicked: root.current = tab.modelData.key
                }
            }
        }
    }
    Rectangle { anchors.top: bar.bottom; width: parent.width; height: 1; color: Theme.border }

    StackLayout {
        anchors.top: bar.bottom
        anchors.topMargin: 1
        anchors.left: parent.left
        anchors.right: parent.right
        anchors.bottom: parent.bottom
        currentIndex: ["flight", "actions", "mission", "messages", "inspector", "link"].indexOf(root.current)

        Flickable {
            id: flightPage
            contentHeight: flightHud.implicitHeight + 24
            clip: true
            boundsBehavior: Flickable.StopAtBounds
            ScrollMark { flick: flightPage }
            Loader {
                id: flightHud
                x: 12; y: 12
                width: flightPage.width - 24
                active: root.withFlight
                sourceComponent: Hud {}
            }
        }
        ActionPanel {}
        MissionPanel {}
        MessagesPanel {}
        InspectorPanel {}
        LinkPanel {}
    }
}
