import QtQuick 2.12
import QtQuick.Layouts 1.3

Item {
  width: 234
  height: 78
  Layout.minimumWidth: 234
  Layout.minimumHeight: 78

  Rectangle {
    x: 12
    y: 12
    width: 218
    height: 58
    radius: 8
    color: "#e6121a25"
    border.color: "#30ffffff"
    MouseArea {
      anchors.fill: parent
      cursorShape: Qt.PointingHandCursor
      onClicked: CircuitView.toggleSensors()
    }
    Row {
      anchors.centerIn: parent
      Repeater {
        model: ["FPS", "m/s", "RTF"]
        delegate: Item {
          width: 68
          height: 42
          Rectangle {
            visible: index > 0
            width: 1
            height: 28
            anchors.verticalCenter: parent.verticalCenter
            color: "#344354"
          }
          Column {
            anchors.centerIn: parent
            spacing: 1
            Text {
              anchors.horizontalCenter: parent.horizontalCenter
              color: index !== 0 ? "#f7f9fd" : CircuitView.fps >= 30 ? "#72edbf" : "#ffbb70"
              font.pixelSize: 18
              font.bold: true
              text: index === 0 ? CircuitView.fps :
                    index === 1 ? CircuitView.speed.toFixed(2) : CircuitView.rate.toFixed(2)
            }
            Text {
              anchors.horizontalCenter: parent.horizontalCenter
              text: modelData
              color: "#b1c1d5"
              font.pixelSize: 11
              font.letterSpacing: 0.6
            }
          }
        }
      }
    }
  }
}
