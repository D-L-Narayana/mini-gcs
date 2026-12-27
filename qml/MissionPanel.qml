pragma ComponentBehavior: Bound
import QtQuick
import QtQuick.Layouts

// Mission planning: waypoints placed on the map, or a survey pattern generated over a polygon,
// then uploaded with the MAVLink mission protocol and verified by reading it back.
Item {
    id: root
    readonly property var mission: Gcs.mission

    ColumnLayout {
        anchors.fill: parent
        anchors.margins: 12
        spacing: 8

        RowLayout {   // summary
            Layout.fillWidth: true
            spacing: 8
            StatTile { Layout.fillWidth: true; label: "ITEMS"; value: root.mission.count.toString(); note: root.mission.dirty ? "not uploaded" : "" }
            StatTile { Layout.fillWidth: true; label: "ROUTE"; value: Theme.distance(root.mission.totalDistance) }
        }
        RowLayout {
            Layout.fillWidth: true
            spacing: 8
            TText { text: "Altitude for new items"; color: Theme.textMuted; font.pixelSize: 12; Layout.fillWidth: true }
            TField {
                Layout.preferredWidth: 92
                text: Math.round(root.mission.defaultAltitude).toString()
                suffix: "m"
                validator: IntValidator { bottom: 2; top: 500 }
                inputMethodHints: Qt.ImhDigitsOnly
                onEdited: root.mission.defaultAltitude = Number(text) || 30
            }
        }

        Rectangle {   // survey generator
            Layout.fillWidth: true
            implicitHeight: survey.implicitHeight + 20
            radius: Theme.radius
            color: Theme.surface2
            border.width: 1
            border.color: Theme.border
            ColumnLayout {
                id: survey
                x: 10; y: 10
                width: parent.width - 20
                spacing: 8
                RowLayout {
                    Layout.fillWidth: true
                    TText { text: "SURVEY"; color: Theme.textFaint; font.pixelSize: 10; font.weight: Font.Medium; font.letterSpacing: 0.9; Layout.fillWidth: true }
                    TText {
                        text: root.mission.surveyPolygon.length >= 3 ? Theme.fixed(root.mission.surveyArea, 2) + " ha"
                                                                     : root.mission.surveyPolygon.length + " of 3 corners"
                        color: Theme.textMuted
                        font.pixelSize: 11
                    }
                }
                RowLayout {
                    Layout.fillWidth: true
                    spacing: 8
                    TText { text: "Spacing"; color: Theme.textMuted; font.pixelSize: 12 }
                    TField { id: spacing; Layout.fillWidth: true; text: "40"; suffix: "m"; validator: IntValidator { bottom: 3; top: 500 } }
                    TText { text: "Angle"; color: Theme.textMuted; font.pixelSize: 12 }
                    TField { id: angle; Layout.fillWidth: true; text: "90"; suffix: "°"; validator: IntValidator { bottom: 0; top: 359 } }
                }
                RowLayout {
                    Layout.fillWidth: true
                    spacing: 8
                    TButton {
                        Layout.fillWidth: true
                        kind: "primary"
                        icon: "polygon"
                        text: "Generate survey"
                        enabled: root.mission.surveyPolygon.length >= 3
                        onClicked: root.mission.generateSurvey(Number(spacing.text) || 40, Number(angle.text) || 0, true)
                    }
                    TButton { icon: "x"; text: "Area"; enabled: root.mission.surveyPolygon.length > 0; onClicked: root.mission.clearSurvey() }
                }
            }
        }

        Rectangle {   // item list
            Layout.fillWidth: true
            Layout.fillHeight: true
            Layout.minimumHeight: 80
            radius: Theme.radius
            color: Theme.surface2
            border.width: 1
            border.color: Theme.border
            clip: true
            TText {
                visible: root.mission.count === 0
                anchors.centerIn: parent
                width: parent.width - 40
                horizontalAlignment: Text.AlignHCenter
                wrapMode: Text.WordWrap
                elide: Text.ElideNone
                color: Theme.textFaint
                font.pixelSize: 12
                text: "No mission yet. Use the Waypoint or Survey area tool on the map."
            }
            ListView {
                id: list
                anchors.fill: parent
                anchors.margins: 1
                model: root.mission
                boundsBehavior: Flickable.StopAtBounds
                ScrollMark { flick: list }
                delegate: Item {
                    id: row
                    required property int index
                    required property string name
                    required property string label
                    required property real alt
                    required property bool hasLocation
                    width: ListView.view.width
                    height: 34
                    Rectangle { visible: row.index > 0; width: parent.width; height: 1; color: Theme.border }
                    Rectangle {
                        x: 9
                        anchors.verticalCenter: parent.verticalCenter
                        width: 20; height: 20; radius: 10
                        color: Theme.bg
                        border.width: 1
                        border.color: Theme.borderStrong
                        TText { anchors.centerIn: parent; text: row.label; font.pixelSize: 10; font.weight: Font.DemiBold }
                    }
                    TText { x: 38; anchors.verticalCenter: parent.verticalCenter; text: row.name; font.pixelSize: 12 }
                    TText {
                        anchors.right: remove.left; anchors.rightMargin: 8
                        anchors.verticalCenter: parent.verticalCenter
                        visible: row.hasLocation || row.label === "T"
                        text: Theme.fixed(row.alt, 0) + " m"
                        color: Theme.textMuted
                        font.pixelSize: 12
                    }
                    TButton {
                        id: remove
                        anchors.right: parent.right; anchors.rightMargin: 6
                        anchors.verticalCenter: parent.verticalCenter
                        width: 26
                        compact: true
                        kind: "ghost"
                        icon: "x"
                        onClicked: root.mission.removeAt(row.index)
                    }
                }
            }
        }

        RowLayout {   // append items
            Layout.fillWidth: true
            spacing: 6
            TButton { Layout.fillWidth: true; compact: true; text: "+ Take-off"; onClicked: root.mission.addTakeoff() }
            TButton { Layout.fillWidth: true; compact: true; text: "+ Return"; onClicked: root.mission.addReturn() }
            TButton { Layout.fillWidth: true; compact: true; text: "+ Land"; onClicked: root.mission.addLand() }
            TButton { compact: true; icon: "trash"; kind: "danger"; enabled: root.mission.count > 0; onClicked: root.mission.clear() }
        }

        Rectangle {   // transfer progress
            visible: Gcs.transferBusy
            Layout.fillWidth: true
            implicitHeight: 34
            radius: Theme.radius
            color: Theme.surface2
            border.width: 1
            border.color: Theme.alpha(Theme.accent, 0.5)
            clip: true
            Rectangle { width: parent.width * Gcs.transferProgress; height: parent.height; radius: parent.radius; color: Theme.alpha(Theme.accent, 0.22) }
            TText { x: 10; anchors.verticalCenter: parent.verticalCenter; text: Gcs.transferText; font.pixelSize: 12 }
            TText {
                anchors.right: parent.right; anchors.rightMargin: 10
                anchors.verticalCenter: parent.verticalCenter
                text: Math.round(Gcs.transferProgress * 100) + "%"
                color: Theme.textMuted; font.pixelSize: 12
            }
        }
        RowLayout {
            Layout.fillWidth: true
            spacing: 8
            TButton {
                Layout.fillWidth: true
                kind: "primary"
                icon: "upload"
                text: "Upload"
                enabled: Gcs.canCommand && Gcs.active !== null && root.mission.count > 0 && !Gcs.transferBusy
                onClicked: Gcs.uploadMission()
            }
            TButton {
                Layout.fillWidth: true
                icon: "download"
                text: "Download"
                enabled: Gcs.canCommand && Gcs.active !== null && !Gcs.transferBusy
                onClicked: Gcs.downloadMission()
            }
        }
    }
}
