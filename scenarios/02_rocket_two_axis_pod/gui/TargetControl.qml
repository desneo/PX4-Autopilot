import QtQuick 2.9
import QtQuick.Controls 2.2
import QtQuick.Layouts 1.3

Item {
  id: root
  anchors.fill: parent
  Layout.minimumWidth: 350
  Layout.minimumHeight: 700
  property bool followCollapsed: false
  property bool radarCollapsed: true
  property bool targetCollapsed: true
  property bool rebuildingAircraftModel: false
  property bool observedTargetRunning: TargetControl.running
  property string observedTargetModel: TargetControl.targetModel
  property var observedTargetModels: TargetControl.targetModels
  property bool observedFollowing: TargetControl.following
  property bool observedCameraBusy: TargetControl.cameraBusy
  property int observedAircraftCount: TargetControl.aircraftCount
  property var observedAircraftIds: TargetControl.aircraftIds
  property string observedAircraftPrefix: TargetControl.aircraftPrefix

  onObservedTargetRunningChanged: root.refreshAircraftModel()
  onObservedTargetModelChanged: root.refreshAircraftModel()
  onObservedTargetModelsChanged: root.refreshAircraftModel()
  onObservedFollowingChanged: root.syncAircraftSelection()
  onObservedCameraBusyChanged: root.syncAircraftSelection()
  onObservedAircraftCountChanged: root.refreshAircraftModel()
  onObservedAircraftIdsChanged: root.refreshAircraftModel()
  onObservedAircraftPrefixChanged: root.refreshAircraftModel()

  function selectedModel() {
    return targetModel.currentIndex === 1 ? "xiaomotuo" :
           targetModel.currentIndex === 2 ? "xiaobianfu" : ""
  }
  function speedMinimum() { return targetModel.currentIndex === 1 ? 25 : 10 }
  function speedMaximum() { return targetModel.currentIndex === 1 ? 65 : 30 }
  function selectedTrajectory() {
    if (trajectoryBox.currentIndex === 1) return "circle"
    if (trajectoryBox.currentIndex === 2) return "sine"
    if (trajectoryBox.currentIndex === 3) return "stationary"
    return "line"
  }
  function targetDisplayName(model) {
    var suffix = model.match(/_([2-4])$/)
    var number = suffix ? " " + suffix[1] : ""
    if (model.indexOf("xiaomotuo") === 0) return "靶机" + number + " · 小摩托"
    if (model.indexOf("xiaobianfu") === 0) return "靶机" + number + " · 小蝙蝠"
    return "靶机"
  }
  function refreshAircraftModel() {
    var selectedEntity = TargetControl.followingEntity
    rebuildingAircraftModel = true
    aircraftOptions.clear()
    aircraftOptions.append({"label": "请选择飞机", "entity": ""})
    var aircraftIds = TargetControl.aircraftIds
    if (!aircraftIds || aircraftIds.length === 0) {
      aircraftIds = []
      for (var fallback = 1; fallback <= TargetControl.aircraftCount; ++fallback)
        aircraftIds.push(fallback)
    }
    for (var rowIdx = 0; rowIdx < aircraftIds.length; ++rowIdx) {
      var aircraftId = aircraftIds[rowIdx]
      aircraftOptions.append({
        "label": "飞机 " + aircraftId + " · PX4",
        "entity": TargetControl.aircraftPrefix + aircraftId
      })
    }
    if (TargetControl.running) {
      var targetModels = TargetControl.targetModels
      if (targetModels.length === 0 && TargetControl.targetModel.length > 0)
        targetModels = [TargetControl.targetModel]
      for (var targetIndex = 0; targetIndex < targetModels.length; ++targetIndex) {
        aircraftOptions.append({
          "label": root.targetDisplayName(targetModels[targetIndex]),
          "entity": targetModels[targetIndex]
        })
      }
    }
    var selectedIndex = 0
    for (var row = 1; row < aircraftOptions.count; ++row) {
      if (aircraftOptions.get(row).entity === selectedEntity) {
        selectedIndex = row
        break
      }
    }
    aircraftCombo.currentIndex = selectedIndex
    rebuildingAircraftModel = false
  }
  function syncAircraftSelection() {
    if (!TargetControl.cameraBusy && !TargetControl.following) {
      rebuildingAircraftModel = true
      aircraftCombo.currentIndex = 0
      rebuildingAircraftModel = false
    }
  }
  function stationValid(value) {
    var separator = value.lastIndexOf(":")
    if (separator <= 0 || separator === value.length - 1)
      return false
    var port = Number(value.substring(separator + 1))
    return isFinite(port) && port >= 1 && port <= 65535
  }
  function validateRadar() {
    var rate = Number(radarRateField.text)
    if (!isFinite(rate) || rate < 1.0 || rate > 2.0)
      return "雷达航迹频率必须在 1.0～2.0 Hz"
    if (!root.stationValid(stationField.text.trim()))
      return "地面站地址格式应为 主机:端口"
    return ""
  }
  function validateTarget() {
    if (targetModel.currentIndex === 0)
      return "请先选择小摩托或小蝙蝠"
    var speed = Number(speedField.text)
    if (root.selectedTrajectory() !== "stationary" &&
        (!isFinite(speed) || speed < root.speedMinimum() || speed > root.speedMaximum()))
      return "巡航速度必须在 " + root.speedMinimum() + "～" + root.speedMaximum() + " m/s"
    var altitude = Number(altitudeField.text)
    if (!isFinite(altitude))
      return "海拔高度必须是有效数值"
    var distance = Number(distanceField.text)
    if (!isFinite(distance) || distance < 100 || distance > 10000)
      return "来源距离必须在 100～10000 米"
    var azimuth = Number(azimuthField.text)
    if (!isFinite(azimuth) || azimuth < 0 || azimuth > 360)
      return "起始方位角必须在 0～360 度"
    if (root.selectedTrajectory() !== "stationary") {
      var passOffset = Number(passOffsetField.text)
      if (!isFinite(passOffset) || passOffset < 0 || passOffset >= distance)
        return "偏离中心距离必须大于等于 0 且小于起始距离"
    }
    if (root.selectedTrajectory() === "circle") {
      var radius = Number(radiusField.text)
      if (!isFinite(radius) || radius < 10 || radius > 5000)
        return "盘旋半径必须在 10～5000 米"
    }
    if (root.selectedTrajectory() === "sine") {
      var amplitude = Number(amplitudeField.text)
      var wavelength = Number(wavelengthField.text)
      if (!isFinite(amplitude) || amplitude < 1 || amplitude > 2000)
        return "正弦振幅必须在 1～2000 米"
      if (!isFinite(wavelength) || wavelength < 20 || wavelength > 10000)
        return "正弦波长必须在 20～10000 米"
    }
    if (targetCountBox.currentIndex > 0) {
      var spacing = Number(lateralSpacingField.text)
      var altitudeStep = Number(altitudeStepField.text)
      if (!isFinite(spacing) || spacing < 1 || spacing > 1000)
        return "编队横向间距必须在 1～1000 米"
      if (!isFinite(altitudeStep) || altitudeStep < -1000 || altitudeStep > 1000)
        return "相邻高度差必须在 -1000～1000 米"
    }
    return ""
  }

  ListModel { id: aircraftOptions }

  Component.onCompleted: root.refreshAircraftModel()

  Button {
    id: mapCenterButton
    objectName: "returnToMapCenterButton"
    anchors.top: parent.top
    anchors.right: parent.right
    anchors.topMargin: 8
    anchors.rightMargin: 8
    width: 190
    height: 56
    text: "回到地图中心"
    enabled: !TargetControl.cameraBusy
    onClicked: {
      root.rebuildingAircraftModel = true
      aircraftCombo.currentIndex = 0
      root.rebuildingAircraftModel = false
      TargetControl.ReturnToMapCenter()
    }
    ToolTip.visible: hovered
    ToolTip.text: "退出飞机跟随，回到中心点上方200米俯视地图"
  }

  Flickable {
    anchors.left: parent.left
    anchors.right: parent.right
    anchors.top: parent.top
    anchors.bottom: parent.bottom
    anchors.topMargin: 78
    clip: true
    contentWidth: width
    contentHeight: panels.height
    boundsBehavior: Flickable.StopAtBounds

    Column {
      id: panels
      width: parent.width
      spacing: 4

      Rectangle {
        id: followPanel
        width: parent.width
        height: root.followCollapsed ? 50 : 190
        color: "#e8ffffff"

        Rectangle {
          id: followTitleBar
          objectName: "fixedFollowTitleBar"
          anchors.left: parent.left
          anchors.right: parent.right
          anchors.top: parent.top
          height: 50
          color: "#03a9f4"
          Label {
            anchors.left: parent.left
            anchors.leftMargin: 12
            anchors.verticalCenter: parent.verticalCenter
            text: "飞机定位与跟随"
            color: "white"
            font.pixelSize: 16
          }
          ToolButton {
            id: followCollapseButton
            objectName: "collapseFollowPanelButton"
            anchors.right: parent.right
            anchors.top: parent.top
            anchors.bottom: parent.bottom
            width: 50
            text: root.followCollapsed ? "\u25BE" : "\u25B4"
            contentItem: Text {
              text: followCollapseButton.text
              color: "white"
              horizontalAlignment: Text.AlignHCenter
              verticalAlignment: Text.AlignVCenter
            }
            background: Item {}
            onClicked: root.followCollapsed = !root.followCollapsed
            ToolTip.visible: hovered
            ToolTip.text: root.followCollapsed ? "展开飞机定位与跟随" : "折叠飞机定位与跟随"
          }
        }

        ColumnLayout {
          anchors.left: parent.left
          anchors.right: parent.right
          anchors.top: followTitleBar.bottom
          anchors.bottom: parent.bottom
          anchors.margins: 10
          spacing: 6
          visible: !root.followCollapsed

          Label { text: "选择飞机"; color: "#202124"; font.bold: true }
          RowLayout {
            Layout.fillWidth: true
            spacing: 8
            ComboBox {
              id: aircraftCombo
              objectName: "aircraftFollowCombo"
              Layout.fillWidth: true
              model: aircraftOptions
              textRole: "label"
              enabled: !TargetControl.cameraBusy
              onCurrentIndexChanged: {
                if (root.rebuildingAircraftModel || currentIndex <= 0)
                  return
                var selected = aircraftOptions.get(currentIndex)
                TargetControl.FollowEntity(selected.entity, selected.label)
              }
            }
            Button {
              objectName: "stopFollowingButton"
              text: "停止跟随"
              enabled: TargetControl.following && !TargetControl.cameraBusy
              onClicked: {
                root.rebuildingAircraftModel = true
                aircraftCombo.currentIndex = 0
                root.rebuildingAircraftModel = false
                TargetControl.StopFollowing()
              }
            }
          }
          Label {
            objectName: "cameraStatusLabel"
            Layout.fillWidth: true
            text: TargetControl.cameraStatus
            color: TargetControl.following ? "#2e7d32" : "#607d8b"
            wrapMode: Text.WordWrap
            font.pixelSize: 12
          }
          Item { Layout.fillHeight: true }
        }
      }

      Rectangle {
        id: radarPanel
        width: parent.width
        height: root.radarCollapsed ? 50 : 310
        color: "#e8ffffff"

        Rectangle {
          id: radarTitleBar
          objectName: "fixedRadarTitleBar"
          anchors.left: parent.left
          anchors.right: parent.right
          anchors.top: parent.top
          height: 50
          color: "#03a9f4"
          Label {
            anchors.left: parent.left
            anchors.leftMargin: 12
            anchors.verticalCenter: parent.verticalCenter
            text: "雷达控制"
            color: "white"
            font.pixelSize: 16
          }
          ToolButton {
            id: radarCollapseButton
            objectName: "collapseRadarPanelButton"
            anchors.right: parent.right
            anchors.top: parent.top
            anchors.bottom: parent.bottom
            width: 50
            text: root.radarCollapsed ? "\u25BE" : "\u25B4"
            contentItem: Text {
              text: radarCollapseButton.text
              color: "white"
              horizontalAlignment: Text.AlignHCenter
              verticalAlignment: Text.AlignVCenter
            }
            background: Item {}
            onClicked: root.radarCollapsed = !root.radarCollapsed
            ToolTip.visible: hovered
            ToolTip.text: root.radarCollapsed ? "展开雷达控制" : "折叠雷达控制"
          }
        }

        ColumnLayout {
          anchors.left: parent.left
          anchors.right: parent.right
          anchors.top: radarTitleBar.bottom
          anchors.bottom: parent.bottom
          anchors.margins: 10
          spacing: 6
          visible: !root.radarCollapsed

          GridLayout {
            columns: 2
            columnSpacing: 8
            rowSpacing: 6
            Layout.fillWidth: true
            Label { text: "航迹频率（Hz）"; color: "#202124" }
            TextField {
              id: radarRateField
              objectName: "radarRateField"
              Layout.fillWidth: true
              text: "1.0"
              selectByMouse: true
              enabled: !TargetControl.radarRunning && !TargetControl.radarBusy
              validator: DoubleValidator { bottom: 1.0; top: 2.0; decimals: 2 }
            }
            Label { text: "频率范围"; color: "#202124" }
            Label {
              objectName: "radarRateRangeLabel"
              text: "1.0～2.0 Hz"
              color: "#607d8b"
            }
            Label { text: "地面站地址\n（雷达航迹）"; color: "#202124" }
            TextField {
              id: stationField
              objectName: "stationAddressField"
              Layout.fillWidth: true
              text: TargetControl.stationAddress
              selectByMouse: true
              enabled: !TargetControl.radarRunning && !TargetControl.radarBusy
              onEditingFinished: TargetControl.SetStationAddress(text.trim())
            }
          }
          RowLayout {
            Layout.fillWidth: true
            spacing: 8
            Button {
              objectName: "startRadarButton"
              Layout.fillWidth: true
              text: "启动雷达"
              enabled: !TargetControl.radarBusy
              onClicked: {
                var error = root.validateRadar()
                radarError.text = error
                if (error.length === 0) {
                  TargetControl.SetStationAddress(stationField.text.trim())
                  TargetControl.StartRadar(Number(radarRateField.text), stationField.text.trim())
                }
              }
            }
            Button {
              objectName: "stopRadarButton"
              Layout.fillWidth: true
              text: "停止雷达"
              enabled: TargetControl.radarRunning && !TargetControl.radarBusy
              onClicked: TargetControl.StopRadar()
            }
          }
          Label {
            id: radarError
            objectName: "radarValidationMessage"
            Layout.fillWidth: true
            visible: text.length > 0
            color: "#d32f2f"
            wrapMode: Text.WordWrap
            font.pixelSize: 12
          }
          Label {
            objectName: "radarStatusLabel"
            Layout.fillWidth: true
            text: TargetControl.radarStatus
            color: "#202124"
            wrapMode: Text.WordWrap
            font.pixelSize: 12
          }
          Item { Layout.fillHeight: true }
        }
      }

      Rectangle {
        id: targetPanel
        width: parent.width
        height: root.targetCollapsed ? 50 : Math.max(175, targetContent.implicitHeight + targetTitleBar.height + 24)
        color: "#e8ffffff"

        Rectangle {
          id: targetTitleBar
          objectName: "fixedTargetTitleBar"
          anchors.left: parent.left
          anchors.right: parent.right
          anchors.top: parent.top
          height: 50
          color: "#03a9f4"
          Label {
            anchors.left: parent.left
            anchors.leftMargin: 12
            anchors.verticalCenter: parent.verticalCenter
            text: "靶机控制"
            color: "white"
            font.pixelSize: 16
          }
          ToolButton {
            id: targetCollapseButton
            objectName: "collapseTargetPanelButton"
            anchors.right: parent.right
            anchors.top: parent.top
            anchors.bottom: parent.bottom
            width: 50
            text: root.targetCollapsed ? "\u25BE" : "\u25B4"
            contentItem: Text {
              text: targetCollapseButton.text
              color: "white"
              horizontalAlignment: Text.AlignHCenter
              verticalAlignment: Text.AlignVCenter
            }
            background: Item {}
            onClicked: root.targetCollapsed = !root.targetCollapsed
            ToolTip.visible: hovered
            ToolTip.text: root.targetCollapsed ? "展开靶机控制" : "折叠靶机控制"
          }
        }

        ColumnLayout {
          id: targetContent
          anchors.left: parent.left
          anchors.right: parent.right
          anchors.top: targetTitleBar.bottom
          anchors.margins: 10
          spacing: 6
          visible: !root.targetCollapsed

          Label { text: "启用靶机"; color: "#202124"; font.bold: true }
          ComboBox {
            id: targetModel
            objectName: "targetModelCombo"
            Layout.fillWidth: true
            model: ["不启用", "小摩托", "小蝙蝠"]
            enabled: !TargetControl.busy && !TargetControl.running
            onCurrentIndexChanged: {
              if (currentIndex === 1) speedField.text = "35"
              else if (currentIndex === 2) speedField.text = "10"
              targetError.text = ""
            }
          }
          GridLayout {
            visible: targetModel.currentIndex > 0
            columns: 2
            columnSpacing: 8
            rowSpacing: 5
            Layout.fillWidth: true
            Label { text: "靶机数量"; color: "#202124" }
            ComboBox {
              id: targetCountBox
              objectName: "targetCountCombo"
              Layout.fillWidth: true
              model: ["1 架", "2 架", "3 架", "4 架"]
              onCurrentIndexChanged: targetError.text = ""
            }
            Label { text: "运动轨迹"; color: "#202124" }
            ComboBox {
              id: trajectoryBox
              objectName: "trajectoryCombo"
              Layout.fillWidth: true
              model: ["直线飞行", "圆形盘旋", "正弦摆动", "定点悬停"]
              onCurrentIndexChanged: targetError.text = ""
            }
          }
          GridLayout {
            visible: targetModel.currentIndex > 0
            columns: 2
            columnSpacing: 8
            rowSpacing: 5
            Layout.fillWidth: true
            Label {
              text: "巡航速度（m/s）"; color: "#202124"
              visible: root.selectedTrajectory() !== "stationary"
            }
            TextField {
              id: speedField; objectName: "speedField"; Layout.fillWidth: true
              visible: root.selectedTrajectory() !== "stationary"
              text: "35"; selectByMouse: true
              validator: DoubleValidator { bottom: 0; top: 1000; decimals: 2 }
            }
            Label {
              text: "速度范围"; color: "#202124"
              visible: root.selectedTrajectory() !== "stationary"
            }
            Label {
              objectName: "speedRangeLabel"
              visible: root.selectedTrajectory() !== "stationary"
              text: root.speedMinimum() + "～" + root.speedMaximum() + " m/s"
              color: "#607d8b"
            }
            Label { text: "海拔高度（m）"; color: "#202124" }
            TextField {
              id: altitudeField; objectName: "altitudeField"; Layout.fillWidth: true
              text: TargetControl.defaultAltitudeM.toFixed(2); selectByMouse: true
              validator: DoubleValidator { bottom: -500; top: 10000; decimals: 3 }
            }
            Label {
              objectName: "distanceLabel"
              text: root.selectedTrajectory() === "stationary" ?
                    "悬停距离（距地图中心，m）" : "来源距离（m）"
              color: "#202124"
              Layout.maximumWidth: 155
              wrapMode: Text.WordWrap
            }
            TextField {
              id: distanceField; objectName: "distanceField"; Layout.fillWidth: true
              text: "2000"; selectByMouse: true
              validator: IntValidator { bottom: 100; top: 10000 }
            }
            Label { text: "距离范围"; color: "#202124" }
            Label { objectName: "distanceRangeLabel"; text: "100～10000 m"; color: "#607d8b" }
            Label {
              objectName: "azimuthLabel"
              text: root.selectedTrajectory() === "stationary" ? "悬停方位角（°）" : "起始方位角（°）"
              color: "#202124"
            }
            TextField {
              id: azimuthField
              objectName: "azimuthField"
              Layout.fillWidth: true
              text: "90"
              selectByMouse: true
              validator: DoubleValidator { bottom: 0; top: 360; decimals: 2 }
            }
            Label { text: "方位角范围"; color: "#202124" }
            Label { objectName: "azimuthRangeLabel"; text: "0～360°（北0东90）"; color: "#607d8b" }
            Label {
              objectName: "passSideLabel"
              text: "掠过中心侧"
              color: "#202124"
              visible: root.selectedTrajectory() !== "stationary"
            }
            ComboBox {
              id: passSideBox
              objectName: "passSideCombo"
              Layout.fillWidth: true
              visible: root.selectedTrajectory() !== "stationary"
              model: ["左侧", "右侧"]
            }
            Label {
              objectName: "passOffsetLabel"
              text: "偏离中心距离（m）"
              color: "#202124"
              visible: root.selectedTrajectory() !== "stationary"
            }
            TextField {
              id: passOffsetField
              objectName: "passOffsetField"
              Layout.fillWidth: true
              visible: root.selectedTrajectory() !== "stationary"
              text: "0"
              selectByMouse: true
              validator: DoubleValidator { bottom: 0; top: 10000; decimals: 2 }
            }
            Label {
              text: "偏离说明"
              color: "#202124"
              visible: root.selectedTrajectory() !== "stationary"
            }
            Label {
              objectName: "passOffsetHintLabel"
              text: "0 为直穿中心，须小于起始距离"
              color: "#607d8b"
              visible: root.selectedTrajectory() !== "stationary"
              Layout.fillWidth: true
              wrapMode: Text.WordWrap
            }
            Label {
              text: "盘旋半径（m）"
              color: "#202124"
              visible: root.selectedTrajectory() === "circle"
            }
            TextField {
              id: radiusField
              objectName: "circleRadiusField"
              Layout.fillWidth: true
              visible: root.selectedTrajectory() === "circle"
              text: "300"
              selectByMouse: true
              validator: DoubleValidator { bottom: 10; top: 5000; decimals: 2 }
            }
            Label {
              text: "盘旋方向"
              color: "#202124"
              visible: root.selectedTrajectory() === "circle"
            }
            ComboBox {
              id: circleDirectionBox
              objectName: "circleDirectionCombo"
              Layout.fillWidth: true
              visible: root.selectedTrajectory() === "circle"
              model: ["顺时针", "逆时针"]
            }
            Label {
              text: "摆动振幅（m）"
              color: "#202124"
              visible: root.selectedTrajectory() === "sine"
            }
            TextField {
              id: amplitudeField
              objectName: "sineAmplitudeField"
              Layout.fillWidth: true
              visible: root.selectedTrajectory() === "sine"
              text: "100"
              selectByMouse: true
              validator: DoubleValidator { bottom: 1; top: 2000; decimals: 2 }
            }
            Label {
              text: "摆动波长（m）"
              color: "#202124"
              visible: root.selectedTrajectory() === "sine"
            }
            TextField {
              id: wavelengthField
              objectName: "sineWavelengthField"
              Layout.fillWidth: true
              visible: root.selectedTrajectory() === "sine"
              text: "500"
              selectByMouse: true
              validator: DoubleValidator { bottom: 20; top: 10000; decimals: 2 }
            }
          }
          CheckBox {
            id: formationCheckBox
            objectName: "formationCheckBox"
            visible: targetModel.currentIndex > 0 && targetCountBox.currentIndex > 0
            checked: targetCountBox.currentIndex > 0
            enabled: false
            text: "多靶使用固定编队"
          }
          GridLayout {
            visible: targetModel.currentIndex > 0 && targetCountBox.currentIndex > 0
            columns: 2
            columnSpacing: 8
            rowSpacing: 5
            Layout.fillWidth: true
            Label { text: "相邻横向间距（m）"; color: "#202124" }
            TextField {
              id: lateralSpacingField
              objectName: "lateralSpacingField"
              Layout.fillWidth: true
              text: "30"
              selectByMouse: true
              validator: DoubleValidator { bottom: 1; top: 1000; decimals: 2 }
            }
            Label { text: "相邻高度差（m）"; color: "#202124" }
            TextField {
              id: altitudeStepField
              objectName: "altitudeStepField"
              Layout.fillWidth: true
              text: "0"
              selectByMouse: true
              validator: DoubleValidator { bottom: -1000; top: 1000; decimals: 2 }
            }
          }
          RowLayout {
            visible: targetModel.currentIndex > 0
            Layout.fillWidth: true
            spacing: 8
            Button {
              objectName: "startTargetButton"
              Layout.fillWidth: true
              text: targetCountBox.currentIndex === 0 ? "启动靶机" : "启动全部靶机"
              enabled: !TargetControl.busy
              onClicked: {
                var error = root.validateTarget()
                targetError.text = error
                if (error.length === 0) {
                  TargetControl.StartTargetGroup(
                    root.selectedModel(), targetCountBox.currentIndex + 1,
                    root.selectedTrajectory(),
                    root.selectedTrajectory() === "stationary" ? 0 : Number(speedField.text),
                    Number(altitudeField.text), Number(distanceField.text),
                    Number(azimuthField.text),
                    passSideBox.currentIndex === 0 ? "left" : "right",
                    root.selectedTrajectory() === "stationary" ? 0 : Number(passOffsetField.text),
                    Number(radiusField.text), circleDirectionBox.currentIndex === 0,
                    Number(amplitudeField.text), Number(wavelengthField.text),
                    targetCountBox.currentIndex > 0,
                    Number(lateralSpacingField.text), Number(altitudeStepField.text))
                }
              }
            }
            Button {
              objectName: "stopTargetButton"
              Layout.fillWidth: true
              text: targetCountBox.currentIndex === 0 ? "终止靶机" : "终止全部靶机"
              enabled: TargetControl.running && !TargetControl.busy
              onClicked: TargetControl.StopTarget()
            }
          }
          Label {
            id: targetError
            objectName: "validationMessage"
            Layout.fillWidth: true
            visible: text.length > 0
            color: "#d32f2f"
            wrapMode: Text.WordWrap
            font.pixelSize: 12
          }
          Label {
            objectName: "targetStatusLabel"
            Layout.fillWidth: true
            visible: targetModel.currentIndex > 0
            text: TargetControl.status
            color: "#202124"
            wrapMode: Text.WordWrap
            font.pixelSize: 12
          }
        }
      }
    }
    ScrollBar.vertical: ScrollBar {}
  }
}
