import QtQuick

// Artificial horizon. The sky/ground card is translated by pitch inside a frame rotated by roll,
// which is how the real instrument behaves; only two transforms change per update.
Rectangle {
    id: root
    property real roll: 0       // degrees, positive = right wing down
    property real pitch: 0      // degrees, positive = nose up
    property real heading: 0
    property bool valid: true
    readonly property real pxPerDeg: height / 46

    clip: true
    radius: Theme.radius
    color: Theme.surface3
    border.width: 1
    border.color: Theme.border

    Item {
        id: rollFrame
        anchors.centerIn: parent
        width: 1; height: 1
        rotation: -root.roll
        opacity: root.valid ? 1.0 : 0.35
        Item {
            y: Math.max(-40, Math.min(40, root.pitch)) * root.pxPerDeg
            Rectangle { x: -900; y: -1800; width: 1800; height: 1800; color: Theme.sky; antialiasing: true }
            Rectangle { x: -900; y: 0; width: 1800; height: 1800; color: Theme.ground; antialiasing: true }
            Rectangle { x: -900; y: -0.75; width: 1800; height: 1.5; color: "#f2f5f8"; antialiasing: true }
            Repeater {   // pitch ladder
                model: [-30, -20, -10, 10, 20, 30]
                Item {
                    id: rung
                    required property int modelData
                    y: -modelData * root.pxPerDeg
                    Rectangle { x: -24; y: -0.6; width: 48; height: 1.2; color: Theme.alpha(Theme.white, 0.85); antialiasing: true }
                    TText { x: 29; y: -7; text: Math.abs(rung.modelData); font.pixelSize: 10; color: Theme.alpha(Theme.white, 0.85) }
                    TText { x: -29 - implicitWidth; y: -7; text: Math.abs(rung.modelData); font.pixelSize: 10; color: Theme.alpha(Theme.white, 0.85) }
                }
            }
            Repeater {
                model: [-25, -15, -5, 5, 15, 25]
                Rectangle {
                    required property int modelData
                    x: -11; y: -modelData * root.pxPerDeg - 0.5
                    width: 22; height: 1
                    color: Theme.alpha(Theme.white, 0.6)
                    antialiasing: true
                }
            }
        }
    }
    // Roll scale: fixed ticks along the top, a pointer that moves with the roll angle.
    Item {
        anchors.centerIn: parent
        width: 1; height: 1
        Repeater {
            model: [-45, -30, -15, 0, 15, 30, 45]
            Item {
                required property int modelData
                rotation: modelData
                Rectangle {
                    x: -0.75; y: -(root.height / 2 - 5)
                    width: 1.5; height: modelData % 30 === 0 ? 9 : 6
                    color: Theme.alpha(Theme.white, 0.8)
                    antialiasing: true
                }
            }
        }
        Item {
            rotation: -Math.max(-60, Math.min(60, root.roll))
            Rectangle {
                x: -3.5; y: -(root.height / 2 - 16)
                width: 7; height: 7
                rotation: 45
                color: Theme.warn
                antialiasing: true
            }
        }
    }
    // Fixed aircraft symbol.
    Rectangle { anchors.verticalCenter: parent.verticalCenter; x: parent.width / 2 - 62; width: 38; height: 3; radius: 1.5; color: Theme.warn }
    Rectangle { anchors.verticalCenter: parent.verticalCenter; x: parent.width / 2 + 24; width: 38; height: 3; radius: 1.5; color: Theme.warn }
    Rectangle { anchors.centerIn: parent; width: 7; height: 7; radius: 3.5; color: Theme.warn }

    // Read-outs.
    Rectangle {
        anchors.horizontalCenter: parent.horizontalCenter
        anchors.bottom: parent.bottom
        anchors.bottomMargin: 7
        width: hdg.implicitWidth + 16
        height: 20
        radius: 4
        color: Theme.alpha(Theme.bg, 0.8)
        TText {
            id: hdg
            anchors.centerIn: parent
            text: "HDG " + ("00" + Math.round(root.heading) % 360).slice(-3) + "°"
            font.pixelSize: 11
            font.weight: Font.Medium
        }
    }
    TText {
        x: 8; y: 6
        text: "ROLL " + Theme.fixed(root.roll, 0) + "°"
        font.pixelSize: 10
        color: Theme.alpha(Theme.white, 0.85)
    }
    TText {
        anchors.right: parent.right; anchors.rightMargin: 8; y: 6
        text: "PITCH " + Theme.fixed(root.pitch, 0) + "°"
        font.pixelSize: 10
        color: Theme.alpha(Theme.white, 0.85)
    }
}
