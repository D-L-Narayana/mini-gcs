pragma ComponentBehavior: Bound
import QtQuick
import QtQuick.Layouts

// Commands for the selected vehicle. Every command is acknowledged by the vehicle (COMMAND_ACK),
// retransmitted if the acknowledgement does not arrive, and its outcome appears in Messages.
Flickable {
    id: root
    property var vehicle: Gcs.active
    readonly property bool ready: vehicle !== null && Gcs.canCommand
    contentHeight: column.implicitHeight + 24
    clip: true
    boundsBehavior: Flickable.StopAtBounds
    ScrollMark { flick: root }

    component Heading: TText {
        color: Theme.textFaint
        font.pixelSize: 10
        font.weight: Font.Medium
        font.letterSpacing: 0.9
        Layout.topMargin: 6
    }

    ColumnLayout {
        id: column
        x: 12; y: 12
        width: root.width - 24
        spacing: 8

        Rectangle {   // who the commands go to
            Layout.fillWidth: true
            implicitHeight: 52
            radius: Theme.radius
            color: Theme.surface2
            border.width: 1
            border.color: root.vehicle ? Theme.alpha(root.vehicle.color, 0.6) : Theme.border
            TText {
                x: 12; y: 9
                text: root.vehicle ? root.vehicle.callsign : "No vehicle"
                font.pixelSize: 15
                font.weight: Font.DemiBold
                color: root.vehicle ? root.vehicle.color : Theme.textMuted
            }
            TText {
                x: 12; y: 30
                text: root.vehicle ? root.vehicle.typeName + "  ·  " + root.vehicle.modeName + "  ·  " + root.vehicle.stateText
                                   : "Connect a link to see vehicles"
                color: Theme.textMuted
                font.pixelSize: 11
            }
        }
        Rectangle {   // why commands are unavailable
            visible: root.vehicle !== null && !Gcs.canCommand
            Layout.fillWidth: true
            implicitHeight: 30
            radius: Theme.radius
            color: Theme.alpha(Theme.warn, 0.10)
            border.width: 1
            border.color: Theme.alpha(Theme.warn, 0.4)
            TText {
                anchors.centerIn: parent
                width: parent.width - 20
                horizontalAlignment: Text.AlignHCenter
                text: Gcs.linkKind === "replay" ? "Log replay is read-only" : "Link is not connected"
                color: Theme.warn
                font.pixelSize: 11
            }
        }

        Heading { text: "FLIGHT" }
        RowLayout {
            Layout.fillWidth: true
            spacing: 8
            HoldButton {
                Layout.fillWidth: true
                enabled: root.ready
                text: root.vehicle && root.vehicle.armed ? "DISARM" : "ARM"
                icon: "power"
                tone: root.vehicle && root.vehicle.armed ? Theme.danger : Theme.warn
                onActivated: root.vehicle.armed ? Gcs.disarm() : Gcs.arm()
            }
            HoldButton {
                Layout.fillWidth: true
                enabled: root.ready && root.vehicle.isCopter && !root.vehicle.flying
                text: "TAKE OFF"
                icon: "arrow-up"
                tone: Theme.ok
                onActivated: Gcs.takeoff(Number(takeoffAlt.text) || 20)
            }
        }
        RowLayout {
            Layout.fillWidth: true
            spacing: 8
            TText { text: "Take-off altitude"; color: Theme.textMuted; font.pixelSize: 12; Layout.fillWidth: true }
            TField {
                id: takeoffAlt
                Layout.preferredWidth: 92
                text: "25"
                suffix: "m"
                validator: IntValidator { bottom: 2; top: 120 }
                inputMethodHints: Qt.ImhDigitsOnly
            }
        }
        RowLayout {
            Layout.fillWidth: true
            spacing: 8
            HoldButton {
                Layout.fillWidth: true
                enabled: root.ready && root.vehicle.flying
                text: "RTL"
                icon: "home"
                tone: Theme.accent
                onActivated: Gcs.returnToLaunch()
            }
            HoldButton {
                Layout.fillWidth: true
                enabled: root.ready && root.vehicle.isCopter && root.vehicle.flying
                text: "LAND"
                icon: "arrow-down"
                tone: Theme.accent
                onActivated: Gcs.land()
            }
        }
        RowLayout {
            Layout.fillWidth: true
            spacing: 8
            TButton {
                Layout.fillWidth: true
                enabled: root.ready && root.vehicle.flying
                icon: "hold"
                text: root.vehicle && !root.vehicle.isCopter ? "Loiter" : "Hold position"
                onClicked: Gcs.hold()
            }
            TButton {
                Layout.fillWidth: true
                enabled: root.ready && root.vehicle.missionTotal > 1
                icon: "play"
                text: "Start mission"
                onClicked: Gcs.startMission()
            }
        }

        Heading { text: "FLIGHT MODE" }
        Flow {
            Layout.fillWidth: true
            spacing: 6
            Repeater {
                model: root.vehicle ? root.vehicle.modes : []
                TButton {
                    required property string modelData
                    compact: true
                    enabled: root.ready
                    text: modelData
                    checked: root.vehicle !== null && root.vehicle.modeName === modelData
                    onClicked: Gcs.setMode(modelData)
                }
            }
        }

        Heading { text: "GUIDED" }
        TText {
            Layout.fillWidth: true
            wrapMode: Text.WordWrap
            elide: Text.ElideNone
            color: Theme.textMuted
            font.pixelSize: 12
            text: "Pick Fly here on the map, then click a point: the vehicle switches to GUIDED and flies there at its current altitude."
        }
    }
}
