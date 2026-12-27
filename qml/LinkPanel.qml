pragma ComponentBehavior: Bound
import QtQuick
import QtQuick.Layouts

// Where telemetry comes from, and how the pipeline behind it is doing.
Flickable {
    id: root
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
    component Metric: RowLayout {
        property string label
        property string value
        property color tone: Theme.text
        Layout.fillWidth: true
        TText { text: parent.label; color: Theme.textMuted; font.pixelSize: 12; Layout.fillWidth: true }
        TText { text: parent.value; color: parent.tone; font.pixelSize: 12; font.weight: Font.Medium }
    }

    ColumnLayout {
        id: column
        x: 12; y: 12
        width: root.width - 24
        spacing: 8

        Heading { text: "SOURCE"; Layout.topMargin: 0 }
        RowLayout {
            Layout.fillWidth: true
            spacing: 8
            TButton {
                Layout.fillWidth: true
                icon: "activity"
                text: "Simulator"
                checked: Gcs.linkKind === "sim"
                onClicked: Gcs.connectSim()
            }
            TButton {
                Layout.fillWidth: true
                icon: "play"
                text: "Replay SITL log"
                checked: Gcs.linkKind === "replay"
                onClicked: Gcs.connectReplay("")
            }
        }
        TButton {
            Layout.fillWidth: true
            visible: Gcs.linkKind === "sim"
            kind: "primary"
            icon: "route"
            text: "Fly the demo scenario"
            enabled: Gcs.canCommand && !Gcs.transferBusy
            onClicked: Gcs.runDemo()
        }
        RowLayout {
            visible: Gcs.networkLinks
            Layout.fillWidth: true
            spacing: 8
            TText { text: "UDP"; color: Theme.textMuted; font.pixelSize: 12; Layout.preferredWidth: 30 }
            TField { id: udpPort; Layout.fillWidth: true; text: "14550"; validator: IntValidator { bottom: 1; top: 65535 } }
            TButton { text: "Listen"; checked: Gcs.linkKind === "udp"; onClicked: Gcs.connectUdp(Number(udpPort.text)) }
        }
        RowLayout {
            visible: Gcs.networkLinks
            Layout.fillWidth: true
            spacing: 8
            TText { text: "TCP"; color: Theme.textMuted; font.pixelSize: 12; Layout.preferredWidth: 30 }
            TField { id: tcpHost; Layout.fillWidth: true; text: "127.0.0.1" }
            TField { id: tcpPort; Layout.preferredWidth: 70; text: "5760"; validator: IntValidator { bottom: 1; top: 65535 } }
            TButton { text: "Connect"; checked: Gcs.linkKind === "tcp"; onClicked: Gcs.connectTcp(tcpHost.text, Number(tcpPort.text)) }
        }
        TText {
            visible: !Gcs.networkLinks
            Layout.fillWidth: true
            wrapMode: Text.WordWrap
            elide: Text.ElideNone
            color: Theme.textMuted
            font.pixelSize: 12
            text: "Browsers cannot open UDP or TCP sockets, so this build runs the simulator and log replay. The desktop build connects to real vehicles and SITL."
        }
        TButton {
            Layout.fillWidth: true
            visible: Gcs.linkKind !== ""
            icon: "x"
            text: "Disconnect"
            onClicked: Gcs.disconnectLink()
        }

        Heading { text: "TELEMETRY PIPELINE" }
        Rectangle {
            Layout.fillWidth: true
            implicitHeight: metrics.implicitHeight + 20
            radius: Theme.radius
            color: Theme.surface2
            border.width: 1
            border.color: Theme.border
            ColumnLayout {
                id: metrics
                x: 10; y: 10
                width: parent.width - 20
                spacing: 7
                Metric { label: "Frames per second"; value: Theme.fixed(Gcs.frameRate, 0) }
                Metric { label: "Bytes per second"; value: Theme.count(Gcs.byteRate) }
                Metric { label: "Frames decoded"; value: Theme.count(Gcs.totalFrames) }
                Metric { label: "CRC errors"; value: Theme.count(Gcs.crcErrors); tone: Gcs.crcErrors > 0 ? Theme.warn : Theme.text }
                Metric { label: "Chunks dropped at ingress"; value: Theme.count(Gcs.droppedChunks); tone: Gcs.droppedChunks > 0 ? Theme.warn : Theme.text }
                Rectangle { Layout.fillWidth: true; implicitHeight: 1; color: Theme.border }
                Metric { label: "Bytes in → state, median"; value: Gcs.latencyP50 < 0 ? "-" : Theme.fixed(Gcs.latencyP50, 1) + " µs" }
                Metric { label: "Bytes in → state, p99"; value: Gcs.latencyP99 < 0 ? "-" : Theme.fixed(Gcs.latencyP99, 1) + " µs" }
                Metric { label: "Bytes in → state, worst"; value: Gcs.latencyMax < 0 ? "-" : Theme.fixed(Gcs.latencyMax, 0) + " µs" }
                Rectangle { Layout.fillWidth: true; implicitHeight: 1; color: Theme.border }
                Metric { label: "UI poll, 30 Hz, mean cost"; value: Theme.fixed(Gcs.uiFrameMs * 1000, 0) + " µs" }
                Metric { label: "Threads"; value: Gcs.threaded ? "link · parser · dispatcher · logger · UI" : "single (WebAssembly)" }
            }
        }
        TText {
            Layout.fillWidth: true
            wrapMode: Text.WordWrap
            elide: Text.ElideNone
            color: Theme.textFaint
            font.pixelSize: 11
            text: Gcs.threaded
                  ? "Bytes cross two lock-free rings between the link, parser and dispatcher threads. The UI thread never blocks on telemetry: it samples vehicle state 30 times a second."
                  : "In the browser the same engine runs inline on one thread."
        }

        Heading { visible: Gcs.recordingPath !== ""; text: "RECORDING" }
        TText {
            visible: Gcs.recordingPath !== ""
            Layout.fillWidth: true
            wrapMode: Text.WrapAnywhere
            elide: Text.ElideNone
            color: Theme.textMuted
            font.pixelSize: 11
            text: Gcs.recordingPath + "\n" + Theme.count(Gcs.logRecords) + " records. Opens in Mission Planner, MAVProxy and QGroundControl."
        }

        Heading { text: "ABOUT" }
        TText {
            Layout.fillWidth: true
            wrapMode: Text.WordWrap
            elide: Text.ElideNone
            color: Theme.textFaint
            font.pixelSize: 11
            text: "mini-gcs " + Gcs.version + "  ·  Qt " + Gcs.qtVersion + "  ·  C++17 telemetry engine"
        }
    }
}
