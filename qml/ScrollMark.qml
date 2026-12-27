import QtQuick

// A slim position indicator for a Flickable or ListView. Declare it inside the flickable:
// it re-parents itself to the flickable so it does not scroll with the content.
Rectangle {
    id: root
    required property Flickable flick
    parent: flick
    visible: flick.visibleArea.heightRatio < 0.999
    x: flick.width - width - 2
    y: flick.visibleArea.yPosition * flick.height
    z: 5
    width: 3
    height: Math.max(18, flick.visibleArea.heightRatio * flick.height)
    radius: 1.5
    color: Theme.borderStrong
    opacity: flick.moving ? 0.95 : 0.55
}
