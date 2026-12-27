import QtQuick

// Text with the application's defaults. Tabular figures keep changing numbers from jittering.
Text {
    color: Theme.text
    font.family: Theme.family
    font.pixelSize: 13
    font.features: { "tnum": 1 }
    elide: Text.ElideRight
}
