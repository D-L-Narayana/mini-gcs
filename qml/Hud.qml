import QtQuick
import QtQuick.Layouts

// Flight instruments for the selected vehicle.
ColumnLayout {
    id: root
    property var vehicle: Gcs.active
    readonly property bool live: vehicle !== null
    spacing: 8

    AttitudeIndicator {
        Layout.fillWidth: true
        Layout.preferredHeight: 150
        roll: root.live ? root.vehicle.roll : 0
        pitch: root.live ? root.vehicle.pitch : 0
        heading: root.live ? root.vehicle.heading : 0
        valid: root.live && root.vehicle.online
    }
    GridLayout {
        Layout.fillWidth: true
        columns: 2
        columnSpacing: 8
        rowSpacing: 8
        StatTile {
            Layout.fillWidth: true
            label: "ALTITUDE"
            value: root.live ? Theme.fixed(root.vehicle.altRel, 1) : "-"
            unit: "m"
            note: root.live ? "MSL " + Theme.fixed(root.vehicle.altMsl, 0) : ""
        }
        StatTile {
            Layout.fillWidth: true
            label: "GROUND SPEED"
            value: root.live ? Theme.fixed(root.vehicle.groundSpeed, 1) : "-"
            unit: "m/s"
            note: root.live && !root.vehicle.isCopter ? "AIR " + Theme.fixed(root.vehicle.airSpeed, 0) : ""
        }
        StatTile {
            Layout.fillWidth: true
            label: "CLIMB"
            value: root.live ? (root.vehicle.climb > 0.05 ? "+" : "") + Theme.fixed(root.vehicle.climb, 1) : "-"
            unit: "m/s"
            note: root.live ? Theme.fixed(root.vehicle.batteryCurrent, 0) + " A" : ""
        }
        StatTile {
            Layout.fillWidth: true
            label: "FROM HOME"
            value: root.live && root.vehicle.hasHome ? Theme.fixed(root.vehicle.distanceHome, 0) : "-"
            unit: "m"
        }
        StatTile {
            Layout.fillWidth: true
            label: "BATTERY"
            value: root.live && root.vehicle.batteryPct >= 0 ? root.vehicle.batteryPct.toString() : "-"
            unit: "%"
            tone: root.live ? Theme.batteryColor(root.vehicle.batteryPct) : Theme.text
            note: root.live ? Theme.fixed(root.vehicle.batteryVoltage, 1) + " V" : ""
        }
        StatTile {
            Layout.fillWidth: true
            label: "GPS"
            value: root.live ? root.vehicle.satellites.toString() : "-"
            unit: "sats"
            note: root.live ? root.vehicle.gpsFixText + "  HDOP " + Theme.fixed(root.vehicle.hdop, 1) : ""
        }
        StatTile {
            Layout.fillWidth: true
            label: "MISSION"
            value: root.live && root.vehicle.missionTotal > 0 ? root.vehicle.missionSeq + "/" + (root.vehicle.missionTotal - 1) : "-"
            note: root.live && root.vehicle.missionTotal > 0 && root.vehicle.modeName === "AUTO" ? Theme.fixed(root.vehicle.wpDistance, 0) + " m to go" : ""
        }
        StatTile {
            Layout.fillWidth: true
            label: "FLIGHT"
            value: root.live ? Theme.clock(root.vehicle.flightSeconds) : "-"
            note: root.live ? Theme.distance(root.vehicle.flightDistance) : ""
        }
    }
    ChartCard {
        Layout.fillWidth: true
        title: "ALTITUDE"
        unit: "m"
        points: root.live ? root.vehicle.altHistory : []
        lineColor: root.live ? root.vehicle.color : Theme.accent
        minSpan: 10
        zeroBased: true
    }
    ChartCard {
        Layout.fillWidth: true
        title: "GROUND SPEED"
        unit: "m/s"
        points: root.live ? root.vehicle.speedHistory : []
        lineColor: Theme.ok
        minSpan: 5
        zeroBased: true
    }
}
