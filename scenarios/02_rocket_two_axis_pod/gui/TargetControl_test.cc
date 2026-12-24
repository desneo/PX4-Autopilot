#include "TargetControl.hh"

#include <QJsonDocument>
#include <QJsonObject>
#include <QQuickItem>
#include <QSettings>
#include <QtTest/QtTest>
#include <atomic>
#include <cmath>
#include <functional>
#include <gz/common/MouseEvent.hh>
#include <gz/gui/Application.hh>
#include <gz/gui/GuiEvents.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/cameratrack.pb.h>
#include <gz/msgs/gui_camera.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/transport/Node.hh>
#include <tinyxml2.h>

class TargetControlTest : public QObject
{
  Q_OBJECT

  private slots: void FollowsConfiguredAircraft_data();
  private slots: void FollowsConfiguredAircraft();
  private slots: void FollowsExplicitAircraftIdsSubset();
  private slots: void PublishesStartAndReceivesStatus();
};

void TargetControlTest::FollowsConfiguredAircraft_data()
{
  QTest::addColumn<int>("aircraftCount");
  QTest::addColumn<QString>("aircraftPrefix");
  QTest::newRow("single-default-model") << 1 << QString("rocket_two_axis_pod_");
  QTest::newRow("single-aisheng-model") << 1 << QString("rocket_aisheng_d75_");
  QTest::newRow("single-aisheng-d65-model") << 1 << QString("rocket_aisheng_d65_");
  QTest::newRow("single-hf-2603-model") << 1 << QString("rocket_hf_2603_");
  QTest::newRow("single-zhongke-model") << 1 << QString("rocket_zhongke_d80_");
  QTest::newRow("single-jielian-model") << 1 << QString("rocket_jielian_a2416a_");
  QTest::newRow("multiple-configured-model") << 2 << QString("rocket_zhongke_d80_");
}

void TargetControlTest::FollowsConfiguredAircraft()
{
  QFETCH(int, aircraftCount);
  QFETCH(QString, aircraftPrefix);
  const auto configText = QStringLiteral(R"(
    <plugin filename="TargetControl">
      <follow_service>/test/gui/configured_follow</follow_service>
      <aircraft_count>%1</aircraft_count>
      <aircraft_prefix>%2</aircraft_prefix>
    </plugin>)").arg(aircraftCount).arg(aircraftPrefix).toUtf8();
  tinyxml2::XMLDocument config;
  QVERIFY(config.Parse(configText.constData()) == tinyxml2::XML_SUCCESS);

  const QString expectedEntity = aircraftPrefix + QStringLiteral("1");
  std::atomic<int> followRequests{0};
  gz::transport::Node node;
  std::function<bool(const gz::msgs::StringMsg &, gz::msgs::Boolean &)>
      followHandler = [&followRequests, expectedEntity](
          const gz::msgs::StringMsg &_request, gz::msgs::Boolean &_response)
  {
    ++followRequests;
    _response.set_data(_request.data() == expectedEntity.toStdString());
    return true;
  };
  QVERIFY(node.Advertise("/test/gui/configured_follow", followHandler));

  scenario_02::TargetControl plugin;
  plugin.Load(config.RootElement());
  auto *aircraftCombo = plugin.PluginItem()->findChild<QQuickItem *>(
      "aircraftFollowCombo");
  QVERIFY(aircraftCombo);
  QTRY_COMPARE_WITH_TIMEOUT(
      aircraftCombo->property("count").toInt(), aircraftCount + 1, 1000);
  QCOMPARE(aircraftCombo->property("currentIndex").toInt(), 0);
  aircraftCombo->setProperty("currentIndex", 1);
  QTRY_COMPARE_WITH_TIMEOUT(followRequests.load(), 1, 2000);
  QTRY_VERIFY_WITH_TIMEOUT(plugin.Following(), 2000);
  QCOMPARE(plugin.FollowingEntity(), expectedEntity);
  QCOMPARE(plugin.FollowingLabel(), QStringLiteral("飞机 1 · PX4"));
}

void TargetControlTest::FollowsExplicitAircraftIdsSubset()
{
  const auto configText = QStringLiteral(R"(
    <plugin filename="TargetControl">
      <follow_service>/test/gui/subset_follow</follow_service>
      <aircraft_count>2</aircraft_count>
      <aircraft_ids>2,4</aircraft_ids>
      <aircraft_prefix>rocket_jielian_a2416a_</aircraft_prefix>
    </plugin>)").toUtf8();
  tinyxml2::XMLDocument config;
  QVERIFY(config.Parse(configText.constData()) == tinyxml2::XML_SUCCESS);

  std::string requestedEntity;
  std::atomic<int> followRequests{0};
  gz::transport::Node node;
  std::function<bool(const gz::msgs::StringMsg &, gz::msgs::Boolean &)>
      followHandler = [&followRequests, &requestedEntity](
          const gz::msgs::StringMsg &_request, gz::msgs::Boolean &_response)
  {
    requestedEntity = _request.data();
    ++followRequests;
    _response.set_data(true);
    return true;
  };
  QVERIFY(node.Advertise("/test/gui/subset_follow", followHandler));

  scenario_02::TargetControl plugin;
  plugin.Load(config.RootElement());
  auto *aircraftCombo = plugin.PluginItem()->findChild<QQuickItem *>(
      "aircraftFollowCombo");
  QVERIFY(aircraftCombo);
  QTRY_COMPARE_WITH_TIMEOUT(aircraftCombo->property("count").toInt(), 3, 1000);
  aircraftCombo->setProperty("currentIndex", 1);
  QTRY_COMPARE_WITH_TIMEOUT(followRequests.load(), 1, 2000);
  QTRY_VERIFY_WITH_TIMEOUT(plugin.Following(), 2000);
  QCOMPARE(plugin.FollowingEntity(), QStringLiteral("rocket_jielian_a2416a_2"));
  QCOMPARE(plugin.FollowingLabel(), QStringLiteral("飞机 2 · PX4"));
  QCOMPARE(QString::fromStdString(requestedEntity), QStringLiteral("rocket_jielian_a2416a_2"));

  aircraftCombo->setProperty("currentIndex", 2);
  QTRY_COMPARE_WITH_TIMEOUT(followRequests.load(), 2, 2000);
  QTRY_COMPARE_WITH_TIMEOUT(plugin.FollowingEntity(), QStringLiteral("rocket_jielian_a2416a_4"), 2000);
  QCOMPARE(plugin.FollowingLabel(), QStringLiteral("飞机 4 · PX4"));
}

void TargetControlTest::PublishesStartAndReceivesStatus()
{
  QSettings settings(QSettings::IniFormat, QSettings::UserScope,
      QStringLiteral("PX4"), QStringLiteral("Scenario02TargetControl"));
  settings.clear();
  settings.sync();

  tinyxml2::XMLDocument config;
  QVERIFY(config.Parse(R"(
    <plugin filename="TargetControl">
      <command_topic>/test/target/command</command_topic>
      <status_topic>/test/target/status</status_topic>
      <radar_command_topic>/test/radar/command</radar_command_topic>
      <radar_status_topic>/test/radar/status</radar_status_topic>
      <follow_service>/test/gui/follow</follow_service>
      <track_topic>/test/gui/track</track_topic>
      <move_to_pose_service>/test/gui/move_to/pose</move_to_pose_service>
      <center_pose>0 0 200 0 1.5707963267948966 1.5707963267948966</center_pose>
      <aircraft_count>2</aircraft_count>
      <default_altitude_m>104.019969</default_altitude_m>
    </plugin>)") == tinyxml2::XML_SUCCESS);

  gz::transport::Node node;
  QString command;
  QString radarCommand;
  QString followedEntity;
  gz::msgs::CameraTrack trackMessage;
  bool returnedToCenter = false;
  QVERIFY(node.Subscribe<gz::msgs::StringMsg>("/test/target/command",
      std::function<void(const gz::msgs::StringMsg &)>([&command](
          const gz::msgs::StringMsg &_message)
      {
        command = QString::fromStdString(_message.data());
      })));
  QVERIFY(node.Subscribe<gz::msgs::StringMsg>("/test/radar/command",
      std::function<void(const gz::msgs::StringMsg &)>([&radarCommand](
          const gz::msgs::StringMsg &_message)
      {
        radarCommand = QString::fromStdString(_message.data());
      })));
  QVERIFY(node.Subscribe<gz::msgs::CameraTrack>("/test/gui/track",
      std::function<void(const gz::msgs::CameraTrack &)>([&trackMessage](
          const gz::msgs::CameraTrack &_message)
      {
        trackMessage = _message;
      })));
  std::function<bool(const gz::msgs::StringMsg &, gz::msgs::Boolean &)>
      followHandler = [&followedEntity](
      const gz::msgs::StringMsg &_request, gz::msgs::Boolean &_response)
  {
    followedEntity = QString::fromStdString(_request.data());
    _response.set_data(true);
    return true;
  };
  QVERIFY(node.Advertise("/test/gui/follow", followHandler));
  std::function<bool(const gz::msgs::GUICamera &, gz::msgs::Boolean &)>
      centerHandler = [&returnedToCenter](
      const gz::msgs::GUICamera &_request, gz::msgs::Boolean &_response)
  {
    returnedToCenter = _request.has_pose() &&
        qFuzzyCompare(_request.pose().position().z(), 200.0);
    _response.set_data(returnedToCenter);
    return true;
  };
  QVERIFY(node.Advertise("/test/gui/move_to/pose", centerHandler));

  scenario_02::TargetControl plugin;
  plugin.Load(config.RootElement());
  QVERIFY(plugin.PluginItem());
  QCOMPARE(plugin.DefaultAltitudeM(), 104.019969);
  QCOMPARE(plugin.AircraftCount(), 2);
  QCOMPARE(plugin.StationAddress(), QStringLiteral("192.168.1.41:7790"));
  plugin.SetStationAddress(QStringLiteral("192.168.1.100:7790"));
  scenario_02::TargetControl restoredSettings;
  QCOMPARE(restoredSettings.StationAddress(),
      QStringLiteral("192.168.1.100:7790"));
  QVERIFY(plugin.PluginItem()->findChild<QQuickItem *>("returnToMapCenterButton"));
  QVERIFY(plugin.PluginItem()->findChild<QQuickItem *>("fixedFollowTitleBar"));
  auto *aircraftCombo = plugin.PluginItem()->findChild<QQuickItem *>(
      "aircraftFollowCombo");
  QVERIFY(aircraftCombo);
  QTRY_COMPARE_WITH_TIMEOUT(aircraftCombo->property("count").toInt(), 3, 1000);
  QVERIFY(plugin.PluginItem()->findChild<QQuickItem *>("stopFollowingButton"));
  QVERIFY(plugin.PluginItem()->findChild<QQuickItem *>("fixedTargetTitleBar"));
  QVERIFY(plugin.PluginItem()->findChild<QQuickItem *>("fixedRadarTitleBar"));
  auto *collapseButton = plugin.PluginItem()->findChild<QQuickItem *>(
      "collapseTargetPanelButton");
  QVERIFY(collapseButton);
  auto *radarCollapseButton = plugin.PluginItem()->findChild<QQuickItem *>(
      "collapseRadarPanelButton");
  QVERIFY(radarCollapseButton);
  auto *targetModel = plugin.PluginItem()->findChild<QQuickItem *>(
      "targetModelCombo");
  auto *speedRange = plugin.PluginItem()->findChild<QQuickItem *>(
      "speedRangeLabel");
  auto *distanceRange = plugin.PluginItem()->findChild<QQuickItem *>(
      "distanceRangeLabel");
  QVERIFY(targetModel);
  QVERIFY(speedRange);
  QVERIFY(distanceRange);
  QVERIFY(plugin.PluginItem()->findChild<QQuickItem *>("targetCountCombo"));
  QVERIFY(plugin.PluginItem()->findChild<QQuickItem *>("trajectoryCombo"));
  QVERIFY(plugin.PluginItem()->findChild<QQuickItem *>("circleRadiusField"));
  QVERIFY(plugin.PluginItem()->findChild<QQuickItem *>("circleDirectionCombo"));
  QVERIFY(plugin.PluginItem()->findChild<QQuickItem *>("sineAmplitudeField"));
  QVERIFY(plugin.PluginItem()->findChild<QQuickItem *>("sineWavelengthField"));
  QVERIFY(plugin.PluginItem()->findChild<QQuickItem *>("formationCheckBox"));
  QVERIFY(plugin.PluginItem()->findChild<QQuickItem *>("lateralSpacingField"));
  QVERIFY(plugin.PluginItem()->findChild<QQuickItem *>("altitudeStepField"));
  QCOMPARE(distanceRange->property("text").toString(),
      QStringLiteral("100～10000 m"));
  QVERIFY(plugin.PluginItem()->findChild<QQuickItem *>("startTargetButton"));
  auto *stopTargetButton = plugin.PluginItem()->findChild<QQuickItem *>(
      "stopTargetButton");
  QVERIFY(stopTargetButton);
  QVERIFY(plugin.PluginItem()->findChild<QQuickItem *>("startRadarButton"));
  QVERIFY(plugin.PluginItem()->findChild<QQuickItem *>("stopRadarButton"));
  auto *radarRateRange = plugin.PluginItem()->findChild<QQuickItem *>(
      "radarRateRangeLabel");
  auto *stationField = plugin.PluginItem()->findChild<QQuickItem *>(
      "stationAddressField");
  QVERIFY(radarRateRange);
  QVERIFY(stationField);
  QCOMPARE(radarRateRange->property("text").toString(),
      QStringLiteral("1.0～2.0 Hz"));

  plugin.FollowEntity("rocket_two_axis_pod_2", "飞机 2 · PX4");
  QTRY_COMPARE_WITH_TIMEOUT(
      followedEntity, QStringLiteral("rocket_two_axis_pod_2"), 2000);
  QTRY_VERIFY_WITH_TIMEOUT(plugin.Following(), 2000);
  QTRY_COMPARE_WITH_TIMEOUT(trackMessage.track_mode(),
      gz::msgs::CameraTrack::FOLLOW, 2000);
  QCOMPARE(QString::fromStdString(trackMessage.follow_target().name()),
      QStringLiteral("rocket_two_axis_pod_2"));
  QCOMPARE(trackMessage.follow_pgain(), 1.0);
  QCOMPARE(trackMessage.track_pgain(), 1.0);
  QCOMPARE(trackMessage.follow_offset().x(), -12.0);
  QCOMPARE(trackMessage.follow_offset().z(), 6.0);
  QCOMPARE(plugin.FollowingEntity(), QStringLiteral("rocket_two_axis_pod_2"));
  QCOMPARE(plugin.FollowingLabel(), QStringLiteral("飞机 2 · PX4"));

  const double initialRadius = std::hypot(
      std::hypot(trackMessage.follow_offset().x(),
                 trackMessage.follow_offset().y()),
      trackMessage.follow_offset().z());
  gz::common::MouseEvent scrollMouse;
  scrollMouse.SetType(gz::common::MouseEvent::SCROLL);
  scrollMouse.SetScroll(0, -1);
  gz::gui::events::ScrollOnScene scrollEvent(scrollMouse);
  QVERIFY(!plugin.eventFilter(nullptr, &scrollEvent));
  QTRY_VERIFY_WITH_TIMEOUT(std::hypot(
      std::hypot(trackMessage.follow_offset().x(),
                 trackMessage.follow_offset().y()),
      trackMessage.follow_offset().z()) < initialRadius, 2000);
  QCOMPARE(trackMessage.track_mode(), gz::msgs::CameraTrack::FOLLOW);
  QCOMPARE(QString::fromStdString(trackMessage.follow_target().name()),
      QStringLiteral("rocket_two_axis_pod_2"));

  for (int index = 0; index < 30; ++index)
    QVERIFY(!plugin.eventFilter(nullptr, &scrollEvent));
  QTRY_VERIFY_WITH_TIMEOUT(std::hypot(
      std::hypot(trackMessage.follow_offset().x(),
                 trackMessage.follow_offset().y()),
      trackMessage.follow_offset().z()) < 0.5, 2000);
  const double closestRadius = std::hypot(
      std::hypot(trackMessage.follow_offset().x(),
                 trackMessage.follow_offset().y()),
      trackMessage.follow_offset().z());
  QVERIFY(closestRadius >= 0.249);

  gz::common::MouseEvent pressMouse;
  pressMouse.SetType(gz::common::MouseEvent::PRESS);
  pressMouse.SetButton(gz::common::MouseEvent::MIDDLE);
  pressMouse.SetButtons(gz::common::MouseEvent::MIDDLE);
  pressMouse.SetPos(100, 100);
  gz::gui::events::MousePressOnScene pressEvent(pressMouse);
  QVERIFY(!plugin.eventFilter(nullptr, &pressEvent));
  gz::common::MouseEvent dragMouse;
  dragMouse.SetType(gz::common::MouseEvent::MOVE);
  dragMouse.SetButtons(gz::common::MouseEvent::MIDDLE);
  dragMouse.SetPrevPos(100, 100);
  dragMouse.SetPos(140, 120);
  gz::gui::events::DragOnScene dragEvent(dragMouse);
  const double beforeOrbitY = trackMessage.follow_offset().y();
  QVERIFY(!plugin.eventFilter(nullptr, &dragEvent));
  QTRY_VERIFY_WITH_TIMEOUT(
      std::abs(trackMessage.follow_offset().y() - beforeOrbitY) > 0.01, 2000);
  QCOMPARE(trackMessage.track_mode(), gz::msgs::CameraTrack::FOLLOW);
  QCOMPARE(QString::fromStdString(trackMessage.follow_target().name()),
      QStringLiteral("rocket_two_axis_pod_2"));

  plugin.StopFollowing();
  QVERIFY(!plugin.Following());
  plugin.ReturnToMapCenter();
  QTRY_VERIFY_WITH_TIMEOUT(returnedToCenter, 2000);
  QTRY_VERIFY_WITH_TIMEOUT(!plugin.CameraBusy(), 2000);

  auto *speedField = plugin.PluginItem()->findChild<QQuickItem *>("speedField");
  QVERIFY(speedField);

  targetModel->setProperty("currentIndex", 1);
  QTRY_COMPARE(speedRange->property("text").toString(),
      QStringLiteral("25～65 m/s"));
  QCOMPARE(speedField->property("text").toString(), QStringLiteral("35"));
  targetModel->setProperty("currentIndex", 2);
  QTRY_COMPARE(speedRange->property("text").toString(),
      QStringLiteral("10～30 m/s"));
  QCOMPARE(speedField->property("text").toString(), QStringLiteral("10"));

  QVERIFY(plugin.PluginItem()->property("targetCollapsed").toBool());
  QVERIFY(QMetaObject::invokeMethod(collapseButton, "clicked"));
  QTRY_VERIFY_WITH_TIMEOUT(
      !plugin.PluginItem()->property("targetCollapsed").toBool(), 1000);
  QVERIFY(QMetaObject::invokeMethod(collapseButton, "clicked"));
  QTRY_VERIFY_WITH_TIMEOUT(
      plugin.PluginItem()->property("targetCollapsed").toBool(), 1000);
  QVERIFY(plugin.PluginItem()->property("radarCollapsed").toBool());
  QVERIFY(QMetaObject::invokeMethod(radarCollapseButton, "clicked"));
  QTRY_VERIFY_WITH_TIMEOUT(
      !plugin.PluginItem()->property("radarCollapsed").toBool(), 1000);

  plugin.StartTarget(
      "xiaomotuo", 35, 104.019969, 2000, "east_west");
  QTRY_VERIFY_WITH_TIMEOUT(!command.isEmpty(), 2000);
  const auto object = QJsonDocument::fromJson(command.toUtf8()).object();
  QCOMPARE(object.value("command").toString(), QString("start"));
  QCOMPARE(object.value("model").toString(), QString("xiaomotuo"));
  QCOMPARE(object.value("speed").toDouble(), 35.0);
  QVERIFY(!object.contains(QStringLiteral("station_address")));

  plugin.busy = false;
  command.clear();
  plugin.StartTargetGroup(
      "xiaomotuo", 4, "circle", 35, 120, 2000, 135.0, "right", 400.0,
      300, true, 100, 500, true, 30, 10);
  QTRY_VERIFY_WITH_TIMEOUT(!command.isEmpty(), 2000);
  const auto groupObject = QJsonDocument::fromJson(command.toUtf8()).object();
  QCOMPARE(groupObject.value("command").toString(), QString("start"));
  QCOMPARE(groupObject.value("model").toString(), QString("xiaomotuo"));
  QCOMPARE(groupObject.value("count").toInt(), 4);
  QCOMPARE(groupObject.value("trajectory").toString(), QString("circle"));
  QCOMPARE(groupObject.value("azimuth_deg").toDouble(), 135.0);
  QCOMPARE(groupObject.value("pass_side").toString(), QString("right"));
  QCOMPARE(groupObject.value("pass_offset_m").toDouble(), 400.0);
  QCOMPARE(groupObject.value("radius").toDouble(), 300.0);
  QCOMPARE(groupObject.value("clockwise").toBool(), true);
  QCOMPARE(groupObject.value("formation_enabled").toBool(), true);
  QCOMPARE(groupObject.value("lateral_spacing").toDouble(), 30.0);
  QCOMPARE(groupObject.value("altitude_step").toDouble(), 10.0);
  QVERIFY(!groupObject.contains(QStringLiteral("amplitude")));
  QVERIFY(!groupObject.contains(QStringLiteral("direction")));

  // 通过实际 QML 按钮验证两种机型的全部轨迹、方位角/中心偏离参数和悬停切换。
  auto *trajectory = plugin.PluginItem()->findChild<QQuickItem *>("trajectoryCombo");
  auto *azimuthField = plugin.PluginItem()->findChild<QQuickItem *>("azimuthField");
  auto *azimuthLabel = plugin.PluginItem()->findChild<QQuickItem *>("azimuthLabel");
  auto *passSideCombo = plugin.PluginItem()->findChild<QQuickItem *>("passSideCombo");
  auto *passOffsetField = plugin.PluginItem()->findChild<QQuickItem *>("passOffsetField");
  auto *distanceLabel = plugin.PluginItem()->findChild<QQuickItem *>("distanceLabel");
  auto *startButton = plugin.PluginItem()->findChild<QQuickItem *>("startTargetButton");
  QVERIFY(trajectory && speedField && azimuthField && azimuthLabel &&
          passSideCombo && passOffsetField && distanceLabel && startButton);
  QCOMPARE(trajectory->property("count").toInt(), 4);
  QCOMPARE(trajectory->property("currentText").toString(), QStringLiteral("直线飞行"));
  QCOMPARE(azimuthField->property("text").toString(), QStringLiteral("90"));
  QCOMPARE(passOffsetField->property("text").toString(), QStringLiteral("0"));
  plugin.PluginItem()->setProperty("targetCollapsed", false);
  const QStringList trajectories{"line", "circle", "sine", "stationary"};
  for (int modelIndex : {1, 2})
  {
    targetModel->setProperty("currentIndex", modelIndex);
    const QString cruiseSpeed = modelIndex == 1 ? QStringLiteral("40") : QStringLiteral("20");
    speedField->setProperty("text", cruiseSpeed);
    azimuthField->setProperty("text", QStringLiteral("210"));
    passSideCombo->setProperty("currentIndex", 1);
    passOffsetField->setProperty("text", QStringLiteral("500"));
    for (int trajectoryIndex = 0; trajectoryIndex < trajectories.size(); ++trajectoryIndex)
    {
      trajectory->setProperty("currentIndex", trajectoryIndex);
      const bool stationary = trajectoryIndex == 3;
      QTRY_COMPARE(speedField->property("visible").toBool(), !stationary);
      QTRY_COMPARE(speedRange->property("visible").toBool(), !stationary);
      QTRY_COMPARE(passSideCombo->property("visible").toBool(), !stationary);
      QTRY_COMPARE(passOffsetField->property("visible").toBool(), !stationary);
      QCOMPARE(speedField->property("text").toString(), cruiseSpeed);
      if (stationary)
      {
        QCOMPARE(distanceLabel->property("text").toString(),
            QStringLiteral("悬停距离（距地图中心，m）"));
        QCOMPARE(azimuthLabel->property("text").toString(), QStringLiteral("悬停方位角（°）"));
      }
      else
      {
        QCOMPARE(azimuthLabel->property("text").toString(), QStringLiteral("起始方位角（°）"));
      }
      plugin.busy = false;
      command.clear();
      QVERIFY(QMetaObject::invokeMethod(startButton, "clicked"));
      QTRY_VERIFY_WITH_TIMEOUT(!command.isEmpty(), 2000);
      const auto request = QJsonDocument::fromJson(command.toUtf8()).object();
      QCOMPARE(request.value("trajectory").toString(), trajectories[trajectoryIndex]);
      QCOMPARE(request.value("model").toString(),
          modelIndex == 1 ? QStringLiteral("xiaomotuo") : QStringLiteral("xiaobianfu"));
      QCOMPARE(request.value("speed").toDouble(), stationary ? 0.0 : cruiseSpeed.toDouble());
      QCOMPARE(request.value("azimuth_deg").toDouble(), 210.0);
      if (stationary)
      {
        QVERIFY(!request.contains(QStringLiteral("pass_side")));
        QVERIFY(!request.contains(QStringLiteral("pass_offset_m")));
      }
      else
      {
        QCOMPARE(request.value("pass_side").toString(), QStringLiteral("right"));
        QCOMPARE(request.value("pass_offset_m").toDouble(), 500.0);
      }
    }
    trajectory->setProperty("currentIndex", 0);
    QTRY_VERIFY(speedField->property("visible").toBool());
    QCOMPARE(speedField->property("text").toString(), cruiseSpeed);
    QCOMPARE(distanceLabel->property("text").toString(), QStringLiteral("来源距离（m）"));
  }

  // 隐藏的巡航速度与偏离距离不参与悬停校验，切回运动轨迹后仍须校验；方位角超出 0～360 始终拦截。
  auto *validation = plugin.PluginItem()->findChild<QQuickItem *>("validationMessage");
  QVERIFY(validation);
  speedField->setProperty("text", QStringLiteral("0"));
  passOffsetField->setProperty("text", QStringLiteral("2500"));
  trajectory->setProperty("currentIndex", 3);
  plugin.busy = false;
  command.clear();
  QVERIFY(QMetaObject::invokeMethod(startButton, "clicked"));
  QTRY_VERIFY_WITH_TIMEOUT(!command.isEmpty(), 2000);
  QCOMPARE(QJsonDocument::fromJson(command.toUtf8()).object().value("speed").toDouble(), 0.0);
  trajectory->setProperty("currentIndex", 0);
  plugin.busy = false;
  command.clear();
  QVERIFY(QMetaObject::invokeMethod(startButton, "clicked"));
  QVERIFY(command.isEmpty());
  QVERIFY(validation->property("text").toString().contains(QStringLiteral("巡航速度")));
  speedField->setProperty("text", QStringLiteral("18"));
  plugin.busy = false;
  command.clear();
  QVERIFY(QMetaObject::invokeMethod(startButton, "clicked"));
  QVERIFY(command.isEmpty());
  QVERIFY(validation->property("text").toString().contains(QStringLiteral("偏离中心距离")));
  passOffsetField->setProperty("text", QStringLiteral("0"));
  azimuthField->setProperty("text", QStringLiteral("361"));
  plugin.busy = false;
  command.clear();
  QVERIFY(QMetaObject::invokeMethod(startButton, "clicked"));
  QVERIFY(command.isEmpty());
  QVERIFY(validation->property("text").toString().contains(QStringLiteral("起始方位角")));
  azimuthField->setProperty("text", QStringLiteral("90"));

  plugin.StartRadar(1.5, "192.168.1.41:7790");
  QTRY_VERIFY_WITH_TIMEOUT(!radarCommand.isEmpty(), 2000);
  const auto radarObject = QJsonDocument::fromJson(
      radarCommand.toUtf8()).object();
  QCOMPARE(radarObject.value("command").toString(), QString("start"));
  QCOMPARE(radarObject.value("rate_hz").toDouble(), 1.5);
  QCOMPARE(radarObject.value("station_address").toString(),
      QString("192.168.1.41:7790"));

  auto statusPublisher = node.Advertise<gz::msgs::StringMsg>(
      "/test/target/status");
  QVERIFY(statusPublisher.Valid());
  gz::msgs::StringMsg status;
  status.set_data(
      R"({"state":"running","message":"靶机飞行中","model":"xiaomotuo"})");
  for (int attempt = 0; attempt < 20 && !plugin.Running(); ++attempt)
  {
    statusPublisher.Publish(status);
    QTest::qWait(50);
  }
  QTRY_VERIFY_WITH_TIMEOUT(plugin.Running(), 2000);
  QCOMPARE(plugin.Status(), QStringLiteral("靶机飞行中"));
  QCOMPARE(plugin.TargetModel(), QStringLiteral("xiaomotuo"));
  QTRY_COMPARE_WITH_TIMEOUT(aircraftCombo->property("count").toInt(), 4, 1000);

  status.set_data(
      R"({"state":"running","message":"4架靶机编队飞行中","model":"xiaomotuo","target_models":["xiaomotuo","xiaomotuo_2","xiaomotuo_3","xiaomotuo_4"]})");
  statusPublisher.Publish(status);
  QTRY_COMPARE_WITH_TIMEOUT(plugin.TargetModels().size(), 4, 2000);
  QCOMPARE(plugin.TargetModels().at(2), QStringLiteral("xiaomotuo_3"));
  QTRY_COMPARE_WITH_TIMEOUT(aircraftCombo->property("count").toInt(), 7, 1000);

  status.set_data(
      R"({"state":"error","message":"靶机清理失败，请重试终止","model":"xiaomotuo","error":"移除模型失败"})");
  statusPublisher.Publish(status);
  QTRY_COMPARE_WITH_TIMEOUT(
      plugin.Status(), QStringLiteral("靶机清理失败，请重试终止"), 2000);
  QVERIFY(plugin.Running());
  QVERIFY(!plugin.Busy());
  QCOMPARE(plugin.TargetModel(), QStringLiteral("xiaomotuo"));
  QTRY_VERIFY_WITH_TIMEOUT(stopTargetButton->property("enabled").toBool(), 1000);
  QTRY_COMPARE_WITH_TIMEOUT(aircraftCombo->property("count").toInt(), 4, 1000);
  command.clear();
  QVERIFY(QMetaObject::invokeMethod(stopTargetButton, "clicked"));
  QTRY_VERIFY_WITH_TIMEOUT(!command.isEmpty(), 2000);
  QCOMPARE(QJsonDocument::fromJson(command.toUtf8()).object()
      .value("command").toString(), QStringLiteral("stop"));

  status.set_data(R"({"state":"error","message":"启动参数无效"})");
  statusPublisher.Publish(status);
  QTRY_COMPARE_WITH_TIMEOUT(plugin.Status(), QStringLiteral("启动参数无效"), 2000);
  QVERIFY(!plugin.Running());
  QVERIFY(!plugin.Busy());
  QVERIFY(plugin.TargetModel().isEmpty());
  QTRY_VERIFY_WITH_TIMEOUT(!stopTargetButton->property("enabled").toBool(), 1000);
  QTRY_COMPARE_WITH_TIMEOUT(aircraftCombo->property("count").toInt(), 3, 1000);

  status.set_data(R"({"state":"collided","message":"靶机已碰撞"})");
  statusPublisher.Publish(status);
  QTRY_COMPARE_WITH_TIMEOUT(
      plugin.Status(), QStringLiteral("靶机已碰撞"), 2000);
  QVERIFY(plugin.Running());

  auto radarStatusPublisher = node.Advertise<gz::msgs::StringMsg>(
      "/test/radar/status");
  QVERIFY(radarStatusPublisher.Valid());
  status.set_data(
      R"({"state":"running","message":"雷达运行中，当前航迹 2 条","track_count":2})");
  for (int attempt = 0; attempt < 20 && !plugin.RadarRunning(); ++attempt)
  {
    radarStatusPublisher.Publish(status);
    QTest::qWait(50);
  }
  QTRY_VERIFY_WITH_TIMEOUT(plugin.RadarRunning(), 2000);
  QCOMPARE(plugin.RadarTrackCount(), 2);
  QVERIFY(!stationField->property("enabled").toBool());

  plugin.radarResponseTimer.setInterval(20);
  plugin.StopRadar();
  QTRY_VERIFY_WITH_TIMEOUT(!plugin.RadarBusy(), 1000);
  QVERIFY(plugin.RadarStatus().contains(QStringLiteral("响应超时")));

  status.set_data(
      R"({"state":"idle","message":"雷达已停止","track_count":0})");
  radarStatusPublisher.Publish(status);
  QTRY_VERIFY_WITH_TIMEOUT(!plugin.RadarRunning(), 2000);
  QTRY_VERIFY_WITH_TIMEOUT(stationField->property("enabled").toBool(), 2000);
  settings.clear();
  settings.sync();
}

int main(int argc, char **argv)
{
  gz::gui::Application app(argc, argv, gz::gui::WindowType::kDialog);
  TargetControlTest test;
  return QTest::qExec(&test, argc, argv);
}

#include "TargetControl_test.moc"
