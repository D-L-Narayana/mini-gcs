import QtQuick
import MiniGcs

Rectangle {
    id: root
    property string title
    property string unit
    property alias points: chart.points
    property alias lineColor: chart.color
    property alias minSpan: chart.minSpan
    property alias zeroBased: chart.zeroBased
    property int digits: 1

    implicitHeight: 104
    radius: Theme.radius
    color: Theme.surface2
    border.width: 1
    border.color: Theme.border

    TText {
        x: 10; y: 7
        text: root.title
        color: Theme.textFaint
        font.pixelSize: 10
        font.weight: Font.Medium
        font.letterSpacing: 0.9
    }
    TText {
        anchors.right: parent.right; anchors.rightMargin: 10; y: 6
        text: Theme.fixed(chart.lastValue, root.digits) + " " + root.unit
        color: Theme.text
        font.pixelSize: 12
        font.weight: Font.Medium
    }
    Item {
        id: plot
        anchors.fill: parent
        anchors.topMargin: 26
        anchors.bottomMargin: 8
        anchors.leftMargin: 10
        anchors.rightMargin: 34

        Repeater {   // grid: top, middle, bottom
            model: 3
            Rectangle {
                required property int index
                y: Math.round(index * (plot.height - 1) / 2)
                width: plot.width
                height: 1
                color: Theme.border
            }
        }
        ChartItem { id: chart; anchors.fill: parent; lineWidth: 1.6 }
        TText {
            visible: chart.spanSeconds < 1
            anchors.centerIn: parent
            text: "waiting for data"
            color: Theme.textFaint
            font.pixelSize: 11
        }
    }
    TText {
        anchors.left: plot.right; anchors.leftMargin: 5; anchors.top: plot.top; anchors.topMargin: -6
        text: Theme.fixed(chart.maxValue, chart.maxValue - chart.minValue < 5 ? 1 : 0)
        color: Theme.textFaint; font.pixelSize: 10
    }
    TText {
        anchors.left: plot.right; anchors.leftMargin: 5; anchors.bottom: plot.bottom; anchors.bottomMargin: -6
        text: Theme.fixed(chart.minValue, chart.maxValue - chart.minValue < 5 ? 1 : 0)
        color: Theme.textFaint; font.pixelSize: 10
    }
}
