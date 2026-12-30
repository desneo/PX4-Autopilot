#!/usr/bin/env python3

from __future__ import annotations

import importlib.util
import json
import math
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET


HERE = Path(__file__).resolve().parent
SPEC = importlib.util.spec_from_file_location("prepare_world", HERE / "prepare_world.py")
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class PrepareWorldTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        assets = self.root / "world" / "assets"
        assets.mkdir(parents=True)
        (assets / "terrain.dae").write_text("mesh")
        (self.root / "world" / "world.sdf").write_text(
            "<sdf version='1.10'><world name='source'>"
            "<gui><plugin filename='MapCenter' name='地图中心'>"
            "<center_pose>1 2 210 0 1.5707963267948966 1.5707963267948966</center_pose>"
            "</plugin></gui>"
            "<model name='terrain'><link name='link'><visual name='v'><geometry><mesh>"
            "<uri>assets/terrain.dae</uri></mesh></geometry></visual></link></model>"
            "</world></sdf>"
        )

    def tearDown(self):
        self.temp.cleanup()

    def make_model(self, aircraft_id: int, basename: str = "rocket_two_axis_pod") -> Path:
        directory = self.root / f"generated_{aircraft_id}" / basename
        (directory / "meshes").mkdir(parents=True, exist_ok=True)
        (directory / "meshes" / "body.stl").write_text("mesh")
        (directory / "parameters.json").write_text(json.dumps({"simulation": {"spawn_pose": "0 0 0.24 0 0 0"}}))
        path = directory / "model.sdf"
        path.write_text(
            f"<sdf version='1.9'><model name='{basename}'><static>false</static>"
            "<link name='base_link'><collision name='body_collision'><geometry><box>"
            "<size>1 1 1</size></box></geometry></collision>"
            "<visual name='body'><geometry><mesh>"
            f"<uri>model://{basename}/meshes/body.stl</uri>"
            "</mesh></geometry></visual></link>"
            "<plugin name='gz::sim::systems::AdvancedLiftDrag' filename='gz-sim-advanced-lift-drag-system'/>"
            "<plugin name='two_axis::GimbalController' filename='lib.so'>"
            f"<command_topic>/uav_{aircraft_id}/pod/command</command_topic>"
            "</plugin></model></sdf>"
        )
        return path

    def make_aisheng_d65_model(self, aircraft_id: int, basename: str = "rocket_aisheng_d65") -> Path:
        directory = self.root / f"generated_{aircraft_id}" / basename
        (directory / "meshes").mkdir(parents=True, exist_ok=True)
        (directory / "meshes" / "body.stl").write_text("mesh")
        (directory / "parameters.json").write_text(json.dumps({"simulation": {"spawn_pose": "0 0 0.24 0 0 0"}}))
        path = directory / "model.sdf"
        path.write_text(
            f"<sdf version='1.10'><model name='{basename}'><static>false</static>"
            "<link name='base_link'><collision name='body_collision'><geometry><box>"
            "<size>1 1 1</size></box></geometry></collision>"
            "<visual name='body'><geometry><mesh>"
            f"<uri>model://{basename}/meshes/body.stl</uri>"
            "</mesh></geometry></visual></link>"
            "<plugin name='gz::sim::systems::AdvancedLiftDrag' filename='gz-sim-advanced-lift-drag-system'/>"
            "<plugin name='aisheng_d65::GimbalController' filename='libgz-aisheng-d65-controller.so'>"
            f"<command_topic>/uav_{aircraft_id}/pod/command</command_topic>"
            "</plugin></model></sdf>"
        )
        return path

    def make_hf2603_model(self, aircraft_id: int, basename: str = "rocket_hf_2603") -> Path:
        directory = self.root / f"generated_{aircraft_id}" / basename
        (directory / "meshes").mkdir(parents=True, exist_ok=True)
        (directory / "meshes" / "body.stl").write_text("mesh")
        (directory / "parameters.json").write_text(json.dumps({"simulation": {"spawn_pose": "0 0 0.24 0 0 0"}}))
        path = directory / "model.sdf"
        path.write_text(
            f"<sdf version='1.10'><model name='{basename}'><static>false</static>"
            "<link name='base_link'><collision name='body_collision'><geometry><box>"
            "<size>1 1 1</size></box></geometry></collision>"
            "<visual name='body'><geometry><mesh>"
            f"<uri>model://{basename}/meshes/body.stl</uri>"
            "</mesh></geometry></visual></link>"
            "<plugin name='gz::sim::systems::AdvancedLiftDrag' filename='gz-sim-advanced-lift-drag-system'/>"
            "<plugin name='hf_2603::GimbalController' filename='gz-hf-2603-controller'>"
            f"<command_topic>/uav_{aircraft_id}/pod/command</command_topic>"
            "</plugin></model></sdf>"
        )
        return path

    def make_strapdown_model(self, aircraft_id: int) -> Path:
        basename = "rocket_jielian_a2416a"
        directory = self.root / f"generated_{aircraft_id}" / basename
        (directory / "meshes").mkdir(parents=True, exist_ok=True)
        (directory / "parameters.json").write_text(
            json.dumps({"simulation": {"spawn_pose": "0 0 0.24 0 0 0"}})
        )
        path = directory / "model.sdf"
        path.write_text(
            f"<sdf version='1.10'><model name='{basename}'><static>false</static>"
            "<link name='base_link'><collision name='body_collision'><geometry><box>"
            "<size>1 1 1</size></box></geometry></collision></link>"
            "<plugin name='gz::sim::systems::AdvancedLiftDrag' filename='gz-sim-advanced-lift-drag-system'/>"
            "<plugin name='jielian_a2416a::StrapdownController' filename='lib.so'>"
            f"<command_topic>/uav_{aircraft_id}/pod/command</command_topic>"
            "<sim_truth_target_name>stale_target</sim_truth_target_name>"
            "</plugin></model></sdf>"
        )
        return path

    def add_terrain_tile(self):
        path = self.root / "world" / "assets" / "tile.dae"
        path.write_text("""<COLLADA><asset><unit meter='1'/><up_axis>Z_UP</up_axis></asset>
          <library_geometries><geometry id='terrain'><mesh><source id='positions'>
          <float_array id='positions-array' count='12'>0 0 0 20 0 -2 0 20 -4 20 20 -6</float_array>
          <technique_common><accessor source='#positions-array' count='4' stride='3'/></technique_common></source>
          <vertices id='vertices'><input semantic='POSITION' source='#positions'/></vertices>
          <triangles count='2'><input semantic='VERTEX' source='#vertices' offset='0'/><p>0 1 2 1 3 2</p></triangles>
          </mesh></geometry></library_geometries><library_visual_scenes><visual_scene id='Scene'>
          <node id='terrain-node'><instance_geometry url='#terrain'/></node></visual_scene></library_visual_scenes>
          <scene><instance_visual_scene url='#Scene'/></scene></COLLADA>""")
        source = self.root / "world" / "world.sdf"
        tree = ET.parse(source)
        model = ET.SubElement(tree.getroot().find("world"), "model", name="tile_test")
        ET.SubElement(model, "static").text = "true"
        ET.SubElement(model, "pose").text = "0 0 2.5 0 0 0"
        mesh = ET.SubElement(ET.SubElement(ET.SubElement(ET.SubElement(model, "link", name="terrain"), "collision", name="ground"), "geometry"), "mesh")
        ET.SubElement(mesh, "uri").text = str(path)
        tree.write(source)
        return source, path

    def test_wind_cardinal_directions_use_enu_flow_vector_only(self):
        model = self.make_model(1)
        for direction, expected in (
            (0, (10.0, 0.0, 0.0)),
            (90, (0.0, 10.0, 0.0)),
            (180, (-10.0, 0.0, 0.0)),
            (270, (0.0, -10.0, 0.0)),
        ):
            with self.subTest(direction=direction):
                output = self.root / f"run_{direction}" / "world.sdf"
                MODULE.prepare(
                    self.root / "world" / "world.sdf",
                    output,
                    [(1, model)],
                    wind_speed=10,
                    wind_direction=direction,
                )
                world = ET.parse(output).getroot().find("world")
                self.assertEqual(len(world.findall("wind")), 1)
                actual = tuple(map(float, world.findtext("wind/linear_velocity").split()))
                self.assertEqual(actual, expected)
                self.assertFalse(
                    world.findall("plugin[@name='gz::sim::systems::WindEffects']")
                )
                self.assertFalse(world.findall(".//enable_wind"))

    def test_zero_wind_removes_all_source_wind_elements(self):
        source = self.root / "world" / "world.sdf"
        tree = ET.parse(source)
        world = tree.getroot().find("world")
        for velocity in ("1 2 3", "4 5 6"):
            wind = ET.SubElement(world, "wind")
            ET.SubElement(wind, "linear_velocity").text = velocity
        tree.write(source)

        output = self.root / "run" / "world.sdf"
        MODULE.prepare(source, output, [(1, self.make_model(1))], wind_speed=0,
                       wind_direction=123.5)
        self.assertFalse(ET.parse(output).getroot().findall("world/wind"))

    def test_wind_values_must_be_finite_and_in_public_ranges(self):
        source = self.root / "world" / "world.sdf"
        output = self.root / "run" / "world.sdf"
        model = self.make_model(1)
        for speed in (-1, 100.0001, float("nan"), float("inf"), True):
            with self.subTest(speed=speed), self.assertRaisesRegex(ValueError, "风速"):
                MODULE.prepare(source, output, [(1, model)], wind_speed=speed)
        for direction in (-1, 360, float("nan"), float("inf"), True):
            with self.subTest(direction=direction), self.assertRaisesRegex(ValueError, "风向"):
                MODULE.prepare(source, output, [(1, model)], wind_direction=direction)

    def test_enabled_wind_requires_exactly_one_advanced_lift_drag_per_aircraft(self):
        source = self.root / "world" / "world.sdf"
        output = self.root / "run" / "world.sdf"
        model = self.make_model(1)
        tree = ET.parse(model)
        root = tree.getroot().find("model")
        root.remove(root.find(f"plugin[@name='{MODULE.AERODYNAMICS_PLUGIN}']"))
        tree.write(model)
        with self.assertRaisesRegex(ValueError, "必须且只能包含一个.*AdvancedLiftDrag"):
            MODULE.prepare(source, output, [(1, model)], wind_speed=10)

        model = self.make_model(1)
        tree = ET.parse(model)
        root = tree.getroot().find("model")
        ET.SubElement(
            root,
            "plugin",
            name=MODULE.AERODYNAMICS_PLUGIN,
            filename="gz-sim-advanced-lift-drag-system",
        )
        tree.write(model)
        with self.assertRaisesRegex(ValueError, "实际为 2 个"):
            MODULE.prepare(source, output, [(1, model)], wind_speed=10)

    def test_ground_relative_spawn_and_marker_use_interpolated_absolute_height(self):
        source, _ = self.add_terrain_tile()
        output = self.root / "run" / "world.sdf"
        MODULE.prepare(source, output, [(1, self.make_model(1)), (2, self.make_model(2))])
        world = ET.parse(output).getroot().find("world")
        self.assertIsNone(
            world.find(
                "model[@name='tile_test']/link/collision/"
                "surface/contact/collide_bitmask"
            )
        )
        for number, expected_z in ((1, 1.215), (2, .715)):
            model_z = float(world.findtext(f"model[@name='rocket_two_axis_pod_{number}']/pose").split()[2])
            marker_z = float(world.findtext(f"model[@name='POD_LOCATION_MARKER_{number}']/pose").split()[2])
            self.assertAlmostEqual(model_z, expected_z)
            self.assertEqual(marker_z, model_z)

    def test_alternate_model_basename_uses_same_interface(self):
        source, _ = self.add_terrain_tile()
        output = self.root / "run" / "world.sdf"
        MODULE.prepare(
            source, output, [(1, self.make_model(1, "rocket_aisheng_d75"))],
            model_basename="rocket_aisheng_d75")
        world = ET.parse(output).getroot().find("world")
        self.assertIsNotNone(world.find("model[@name='rocket_aisheng_d75_1']"))
        self.assertIsNotNone(world.find("model[@name='POD_LOCATION_MARKER_1']"))
        monitor = world.find("plugin[@name='scenario02::CollisionMonitor']")
        self.assertEqual(monitor.findtext("aircraft_prefix"), "rocket_aisheng_d75_")
        plugin = world.find(
            "model[@name='rocket_aisheng_d75_1']/"
            "plugin[@name='two_axis::GimbalController']"
        )
        self.assertEqual(plugin.findtext("tracking_backend"), "sim_truth")
        self.assertEqual(
            [item.text for item in plugin.findall("sim_truth_target_name")],
            ["rocket_aisheng_d75_1", *MODULE.SIM_TRUTH_DYNAMIC_TARGETS])

    def test_aisheng_d65_uses_independent_controller_and_supports_sim_truth_and_csrt(self):
        source, _ = self.add_terrain_tile()
        for backend in ("sim_truth", "csrt"):
            with self.subTest(backend=backend):
                output = self.root / f"run_d65_{backend}" / "world.sdf"
                MODULE.prepare(
                    source,
                    output,
                    [(1, self.make_aisheng_d65_model(1)), (2, self.make_aisheng_d65_model(2))],
                    model_basename="rocket_aisheng_d65",
                    tracking_backend=backend,
                    target_control=True,
                )
                world = ET.parse(output).getroot().find("world")
                self.assertEqual(
                    world.find("plugin[@name='scenario02::CollisionMonitor']").findtext("aircraft_prefix"),
                    "rocket_aisheng_d65_",
                )
                self.assertEqual(
                    world.find("gui/plugin[@filename='TargetControl']").findtext("aircraft_prefix"),
                    "rocket_aisheng_d65_",
                )
                for aircraft_id in (1, 2):
                    plugin = world.find(
                        f"model[@name='rocket_aisheng_d65_{aircraft_id}']/"
                        "plugin[@name='aisheng_d65::GimbalController']"
                    )
                    self.assertIsNotNone(plugin)
                    self.assertEqual(plugin.findtext("tracking_backend"), backend)
                    self.assertEqual(
                        [item.text for item in plugin.findall("sim_truth_target_name")],
                        ["rocket_aisheng_d65_1", "rocket_aisheng_d65_2", *MODULE.SIM_TRUTH_DYNAMIC_TARGETS],
                    )
        with self.assertRaisesRegex(ValueError, "aisheng_d65::GimbalController"):
            MODULE.prepare(
                source,
                self.root / "run_d65_bad" / "world.sdf",
                [(1, self.make_aisheng_d65_model(1, "rocket_aisheng_d75"))],
                model_basename="rocket_aisheng_d75",
            )

    def test_hf2603_uses_independent_controller_and_supports_sim_truth_and_csrt(self):
        source, _ = self.add_terrain_tile()
        for backend in ("sim_truth", "csrt"):
            with self.subTest(backend=backend):
                output = self.root / f"run_hf2603_{backend}" / "world.sdf"
                MODULE.prepare(
                    source,
                    output,
                    [(1, self.make_hf2603_model(1)), (2, self.make_hf2603_model(2))],
                    model_basename="rocket_hf_2603",
                    tracking_backend=backend,
                    target_control=True,
                )
                world = ET.parse(output).getroot().find("world")
                self.assertEqual(
                    world.find("plugin[@name='scenario02::CollisionMonitor']").findtext("aircraft_prefix"),
                    "rocket_hf_2603_",
                )
                self.assertEqual(
                    world.find("gui/plugin[@filename='TargetControl']").findtext("aircraft_prefix"),
                    "rocket_hf_2603_",
                )
                for aircraft_id in (1, 2):
                    plugin = world.find(
                        f"model[@name='rocket_hf_2603_{aircraft_id}']/"
                        "plugin[@name='hf_2603::GimbalController']"
                    )
                    self.assertIsNotNone(plugin)
                    self.assertEqual(plugin.findtext("tracking_backend"), backend)
                    self.assertEqual(
                        [item.text for item in plugin.findall("sim_truth_target_name")],
                        ["rocket_hf_2603_1", "rocket_hf_2603_2", *MODULE.SIM_TRUTH_DYNAMIC_TARGETS],
                    )
        with self.assertRaisesRegex(ValueError, "hf_2603::GimbalController"):
            MODULE.prepare(
                source,
                self.root / "run_hf2603_bad" / "world.sdf",
                [(1, self.make_hf2603_model(1, "rocket_aisheng_d75"))],
                model_basename="rocket_aisheng_d75",
            )

    def test_jielian_strapdown_targets_and_gui_prefix_follow_selected_model(self):
        output = self.root / "run" / "world.sdf"
        MODULE.prepare(
            self.root / "world" / "world.sdf",
            output,
            [(1, self.make_strapdown_model(1)), (2, self.make_strapdown_model(2))],
            model_basename="rocket_jielian_a2416a",
            tracking_backend="sim_truth",
            target_control=True,
        )
        world = ET.parse(output).getroot().find("world")
        target_names = [
            "rocket_jielian_a2416a_1",
            "rocket_jielian_a2416a_2",
            *MODULE.SIM_TRUTH_DYNAMIC_TARGETS,
        ]
        for aircraft_id in (1, 2):
            plugin = world.find(
                f"model[@name='rocket_jielian_a2416a_{aircraft_id}']/"
                "plugin[@name='jielian_a2416a::StrapdownController']"
            )
            self.assertEqual(
                [item.text for item in plugin.findall("sim_truth_target_name")],
                target_names,
            )
        target_control = world.find("gui/plugin[@filename='TargetControl']")
        self.assertEqual(
            target_control.findtext("aircraft_prefix"), "rocket_jielian_a2416a_"
        )
        collision = world.find("plugin[@name='scenario02::CollisionMonitor']")
        self.assertEqual(
            collision.findtext("aircraft_prefix"), "rocket_jielian_a2416a_"
        )

        with self.assertRaisesRegex(ValueError, "A2416A.*sim_truth"):
            MODULE.prepare(
                self.root / "world" / "world.sdf",
                output,
                [(1, self.make_strapdown_model(1))],
                model_basename="rocket_jielian_a2416a",
                tracking_backend="csrt",
            )

    def test_missing_unsupported_or_uncovered_real_terrain_never_falls_back_to_zero(self):
        source, path = self.add_terrain_tile()
        world = ET.parse(source).getroot().find("world")
        with self.assertRaisesRegex(ValueError, "覆盖范围"):
            MODULE.terrain_heights(world, [(100, 100)])
        original = path.read_text()
        path.write_text(original.replace("Z_UP", "Y_UP"))
        with self.assertRaisesRegex(ValueError, "米制Z_UP"):
            MODULE.terrain_heights(world, [(5, 5)])
        path.unlink()
        with self.assertRaisesRegex(ValueError, "存在的绝对路径DAE"):
            MODULE.terrain_heights(world, [(5, 5)])
        world.find("model[@name='tile_test']").set("name", "unknown_physical_terrain")
        with self.assertRaisesRegex(ValueError, "不能假定地面为0"):
            MODULE.terrain_heights(world, [(5, 5)])

    def test_actual_world_dual_spawn_aligns_normal_and_inherits_five_mm_tail_gap(self):
        assets = HERE.parents[2] / "px4-gazebo-assets"
        source = assets / "worlds/geo_31_992094_118_672531/world.sdf"
        if not source.is_file():
            self.skipTest("实际资产world未配置")
        output = self.root / "run" / "world.sdf"
        models = [(number, self.make_model(number)) for number in (1, 2)]
        for _, path in models:
            (path.parent / "parameters.json").write_text(json.dumps({"simulation": {"spawn_pose": "0 0 0.215 0 0 0"}}))
        MODULE.prepare(source, output, models)
        world = ET.parse(output).getroot().find("world")
        vehicle = ET.parse(assets / "models/vehicles/rocket_racing_quad/model.sdf").getroot().find("model")
        body = vehicle.find("link[@name='base_link']/collision[@name='body_collision']")
        tail_z = float(body.findtext("pose").split()[2])-float(body.findtext("geometry/cylinder/length"))/2
        for number, ground in ((1, 0.299195176088), (2, 0.511744691448)):
            pose = [float(v) for v in world.findtext(f"model[@name='rocket_two_axis_pod_{number}']/pose").split()]
            self.assertAlmostEqual(pose[2], ground+.215, places=10)
            _, normal = MODULE.terrain_surfaces(world, [(pose[0], pose[1])])[0]
            roll, pitch, yaw = pose[3:]
            self.assertEqual(yaw, 0.0)
            up = (math.sin(pitch)*math.cos(roll), -math.sin(roll), math.cos(pitch)*math.cos(roll))
            for actual, expected in zip(up, normal):
                self.assertAlmostEqual(actual, expected, places=10)
            # 机体沿法线倾转，尾底圆面平行三角面；竖直原点高度须乘nz。
            normal_gap = .215*normal[2]+tail_z
            self.assertAlmostEqual(normal_gap, .005, delta=.0003)
            marker_z = float(world.findtext(f"model[@name='POD_LOCATION_MARKER_{number}']/pose").split()[2])
            self.assertEqual(marker_z, pose[2])

    def test_spawn_height_inherits_each_model_and_explicit_override_wins(self):
        first, second = self.make_model(1), self.make_model(2)
        (first.parent / "parameters.json").write_text(json.dumps({"simulation": {"spawn_pose": "0 0 .215 0 0 0"}}))
        (second.parent / "parameters.json").write_text(json.dumps({"simulation": {"spawn_pose": "0 0 .230 0 0 0"}}))
        self.assertEqual(MODULE.spawn_altitude(first, None), .215)
        self.assertEqual(MODULE.spawn_altitude(second, None), .230)
        self.assertEqual(MODULE.spawn_altitude(first, .4), .4)
        (first.parent / "parameters.json").unlink()
        with self.assertRaisesRegex(ValueError, "simulation.spawn_pose"):
            MODULE.spawn_altitude(first, None)
        self.assertEqual(MODULE.spawn_altitude(first, .24), .24)
        for bad in (0, -1, float("nan"), float("inf")):
            with self.subTest(height=bad), self.assertRaises(ValueError):
                MODULE.spawn_altitude(first, bad)

    def test_slope_normal_is_upward_and_pose_yaw_remains_zero(self):
        source, _ = self.add_terrain_tile()
        world = ET.parse(source).getroot().find("world")
        height, normal = MODULE.terrain_surfaces(world, [(5, 5)])[0]
        self.assertAlmostEqual(height, 1.0)
        length = math.sqrt(1.05)
        for actual, expected in zip(normal, (.1/length, .2/length, 1/length)):
            self.assertAlmostEqual(actual, expected)
        roll, pitch = MODULE.ground_roll_pitch(normal)
        up = (math.sin(pitch)*math.cos(roll), -math.sin(roll), math.cos(pitch)*math.cos(roll))
        for actual, expected in zip(up, normal):
            self.assertAlmostEqual(actual, expected)

    def test_two_aircraft_get_unique_names_topics_and_grid_poses(self):
        output = self.root / "run" / "world.sdf"
        MODULE.prepare(
            self.root / "world" / "world.sdf",
            output,
            [(1, self.make_model(1)), (2, self.make_model(2))],
            target_control=True,
        )
        world = ET.parse(output).getroot().find("world")
        self.assertEqual(world.get("name"), "geo_31_992094_118_672531")
        first = world.find("model[@name='rocket_two_axis_pod_1']")
        second = world.find("model[@name='rocket_two_axis_pod_2']")
        self.assertEqual(first.findtext("pose"), "5.25 5 0.24 0 0 0")
        self.assertEqual(second.findtext("pose"), "10.25 5 0.24 0 0 0")
        self.assertEqual(
            {
                collision.findtext("surface/contact/category_bitmask")
                for collision in first.findall(".//link/collision")
            },
            {"1"},
        )
        self.assertEqual(
            {
                collision.findtext("surface/contact/collide_bitmask")
                for collision in second.findall(".//link/collision")
            },
            {"2"},
        )
        for number in (1, 2):
            marker = world.find(f"model[@name='POD_LOCATION_MARKER_{number}']")
            self.assertIsNotNone(marker)
            self.assertFalse(marker.findall(".//collision"))
        # 雷达仍位于世界中心，飞机出生点不进入雷达杆/相位中心。
        self.assertEqual(world.findtext("model[@name='scenario02_radar']/pose"), "0 0 0 0 0 0")
        self.assertEqual(
            first.findtext(".//command_topic"), "/uav_1/pod/command"
        )
        expected_targets = [
            "rocket_two_axis_pod_1",
            "rocket_two_axis_pod_2",
            *MODULE.SIM_TRUTH_DYNAMIC_TARGETS,
        ]
        for model in (first, second):
            controller = model.find("./plugin[@name='two_axis::GimbalController']")
            self.assertEqual(controller.findtext("tracking_backend"), "sim_truth")
            self.assertEqual(
                [item.text for item in controller.findall("sim_truth_target_name")],
                expected_targets,
            )
        self.assertTrue(Path(first.findtext(".//uri")).is_absolute())
        contact_sensor = first.find(".//sensor[@type='contact']")
        self.assertIsNotNone(contact_sensor)
        self.assertEqual(
            contact_sensor.findtext("contact/collision"), "body_collision"
        )
        self.assertEqual(contact_sensor.findtext("update_rate"), "250")
        self.assertIsNotNone(
            world.find("./plugin[@name='gz::sim::systems::Contact']")
        )
        collision_monitor = world.find(
            "./plugin[@name='scenario02::CollisionMonitor']"
        )
        self.assertIsNotNone(collision_monitor)
        self.assertEqual(
            collision_monitor.findtext("event_topic"),
            "/scenario/02/collision/event",
        )
        self.assertIsNone(collision_monitor.find("target_damage_speed_m_s"))
        target_control = world.find("./gui/plugin[@filename='TargetControl']")
        self.assertIsNotNone(target_control)
        self.assertEqual(
            target_control.findtext("command_topic"),
            "/scenario/02/target/command",
        )
        self.assertEqual(target_control.findtext("default_altitude_m"), "100.000000")
        self.assertEqual(target_control.findtext("aircraft_count"), "2")
        self.assertEqual(
            target_control.findtext("center_pose"),
            "1 2 210 0 1.5707963267948966 1.5707963267948966",
        )
        self.assertEqual(target_control.findtext("follow_service"), "/gui/follow")
        self.assertEqual(target_control.findtext("track_topic"), "/gui/track")
        self.assertEqual(
            target_control.findtext("move_to_pose_service"), "/gui/move_to/pose"
        )
        self.assertIsNone(world.find("./gui/plugin[@filename='MapCenter']"))
        gui_properties = {
            item.get("key"): item.text
            for item in target_control.findall("./gz-gui/property")
        }
        self.assertEqual(gui_properties["showTitleBar"], "false")
        self.assertEqual(gui_properties["showDockButton"], "false")
        self.assertEqual(gui_properties["showCloseButton"], "false")
        self.assertEqual(gui_properties["showCollapseButton"], "false")
        self.assertEqual(gui_properties["height"], "700")
        anchors = target_control.find("./gz-gui/anchors")
        self.assertEqual(anchors.get("target"), "3D View")
        self.assertIsNotNone(anchors.find("./line[@own='right'][@target='right']"))
        self.assertIsNotNone(anchors.find("./line[@own='top'][@target='top']"))
        self.assertEqual(
            target_control.findtext("radar_command_topic"),
            "/scenario/02/radar/command",
        )
        radar = world.find("./model[@name='scenario02_radar']")
        self.assertIsNotNone(radar)
        self.assertEqual(radar.findtext("static"), "true")
        self.assertEqual(radar.findtext("link/visual[@name='antenna']/pose"), "0 0 3.0 0 0 0")
        self.assertIsNone(radar.find(".//collision"))
        trajectory = world.find("./plugin[@name='scenario02::TargetTrajectory']")
        self.assertIsNotNone(trajectory)
        self.assertEqual(
            trajectory.findtext("command_topic"),
            "/scenario/02/target/trajectory/command",
        )

    def test_enable_collision_preserves_unfiltered_aircraft_collisions(self):
        output = self.root / "run" / "world.sdf"
        MODULE.prepare(
            self.root / "world" / "world.sdf",
            output,
            [(1, self.make_model(1)), (2, self.make_model(2))],
            enable_aircraft_collision=True,
        )
        aircraft = ET.parse(output).getroot().findall(
            "world/model[@name='rocket_two_axis_pod_1']/link/collision"
        )
        self.assertTrue(aircraft)
        self.assertTrue(
            all(collision.find("surface/contact/collide_bitmask") is None for collision in aircraft)
        )

    def test_rejects_wrong_topic_prefix(self):
        with self.assertRaisesRegex(ValueError, "吊仓话题应为"):
            MODULE.prepare(
                self.root / "world" / "world.sdf",
                self.root / "run" / "world.sdf",
                [(2, self.make_model(1))],
            )

    def test_explicit_csrt_backend_is_written_and_invalid_backend_is_rejected(self):
        output = self.root / "run" / "world.sdf"
        model = self.make_model(1)
        MODULE.prepare(
            self.root / "world" / "world.sdf",
            output,
            [(1, model)],
            tracking_backend="csrt",
        )
        controller = ET.parse(output).getroot().find(
            "world/model[@name='rocket_two_axis_pod_1']/plugin[@name='two_axis::GimbalController']"
        )
        self.assertEqual(controller.findtext("tracking_backend"), "csrt")
        self.assertEqual(
            [item.text for item in controller.findall("sim_truth_target_name")],
            ["rocket_two_axis_pod_1", *MODULE.SIM_TRUTH_DYNAMIC_TARGETS],
        )
        with self.assertRaisesRegex(ValueError, "sim_truth 或 csrt"):
            MODULE.prepare(
                self.root / "world" / "world.sdf",
                output,
                [(1, model)],
                tracking_backend="unknown",
            )

    def test_target_default_altitude_uses_world_center_elevation(self):
        source = self.root / "world" / "world.sdf"
        source.write_text(
            "<sdf version='1.10'><world name='source'>"
            "<spherical_coordinates><elevation>4.019969</elevation>"
            "</spherical_coordinates></world></sdf>"
        )
        output = self.root / "run" / "world.sdf"
        MODULE.prepare(source, output, [(1, self.make_model(1))], target_control=True)
        world = ET.parse(output).getroot().find("world")
        self.assertEqual(
            world.findtext("./gui/plugin[@filename='TargetControl']/default_altitude_m"),
            "104.019969",
        )

    def test_headless_world_loads_target_trajectory_without_control_panel(self):
        output = self.root / "run" / "world.sdf"
        MODULE.prepare(
            self.root / "world" / "world.sdf",
            output,
            [(1, self.make_model(1))],
        )
        world = ET.parse(output).getroot().find("world")
        self.assertIsNone(world.find("./gui/plugin[@filename='TargetControl']"))
        self.assertIsNotNone(world.find("./gui/plugin[@filename='MapCenter']"))
        trajectory = world.find("./plugin[@name='scenario02::TargetTrajectory']")
        self.assertIsNotNone(trajectory)
        self.assertEqual(trajectory.get("filename"), "libTargetTrajectory.so")
        self.assertEqual(
            trajectory.findtext("command_topic"),
            "/scenario/02/target/trajectory/command",
        )
        self.assertIsNotNone(
            world.find("./plugin[@name='scenario02::CollisionMonitor']")
        )
        self.assertIsNotNone(world.find("./model[@name='scenario02_radar']"))

    def test_rejects_aircraft_without_collision_geometry(self):
        model = self.make_model(1)
        tree = ET.parse(model)
        collision = tree.getroot().find(".//collision")
        parent = tree.getroot().find(".//link")
        parent.remove(collision)
        tree.write(model)
        with self.assertRaisesRegex(ValueError, "缺少碰撞体"):
            MODULE.prepare(
                self.root / "world" / "world.sdf",
                self.root / "run" / "world.sdf",
                [(1, model)],
            )

    def test_rejects_unsupported_target_collision_shape_before_start(self):
        model = self.make_model(1)
        tree = ET.parse(model)
        geometry = tree.getroot().find(".//collision/geometry")
        geometry.clear()
        ET.SubElement(geometry, "heightmap")
        tree.write(model)
        with self.assertRaisesRegex(ValueError, "不支持碰撞体形状"):
            MODULE.load_model(1, model)

    def test_non_contiguous_aircraft_ids_write_gui_ids_and_entities(self):
        model2 = self.make_model(2)
        model4 = self.make_model(4)
        output = MODULE.prepare(
            self.root / "world" / "world.sdf",
            self.root / "run" / "world_subset.sdf",
            [(2, model2), (4, model4)],
            target_control=True,
        )
        world = ET.parse(output).getroot().find("world")
        model_names = [m.get("name") for m in world.findall("model") if m.get("name", "").startswith("rocket_two_axis_pod_")]
        self.assertEqual(model_names, ["rocket_two_axis_pod_2", "rocket_two_axis_pod_4"])
        panel = world.find("./gui/plugin[@filename='TargetControl']")
        self.assertIsNotNone(panel)
        self.assertEqual(panel.findtext("aircraft_count"), "2")
        self.assertEqual(panel.findtext("aircraft_ids"), "2,4")


if __name__ == "__main__":
    unittest.main()
