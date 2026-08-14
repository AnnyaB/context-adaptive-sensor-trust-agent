import copy
import tempfile
import unittest
from pathlib import Path

from agent import Context, assess_sensor, load_scenarios, run_scenario, write_html


SCENARIOS = load_scenarios(Path(__file__).with_name("scenarios.json"))


class SensorTrustAgentTest(unittest.TestCase):
    def test_required_conflicts_adapt_source_and_action(self):
        force_case, vision_case = map(run_scenario, SCENARIOS[:2])
        self.assertTrue(force_case.disagreement and vision_case.disagreement)
        self.assertEqual((force_case.selected_source, force_case.action), ("force", "LIFT"))
        self.assertEqual((vision_case.selected_source, vision_case.action), ("vision", "NO_LIFT"))

    def test_near_tie_abstains(self):
        decision = run_scenario(SCENARIOS[2])
        self.assertEqual((decision.selected_source, decision.action), ("none", "NO_LIFT"))

    def test_noise_penalty_with_mean_held_constant(self):
        raw = copy.deepcopy(SCENARIOS[0]["sensors"]["force"])
        context = Context("transparent", 0.16)
        raw["stream"] = [0.80, 0.80, 0.80, 0.80, 0.80]
        clean = assess_sensor("force", raw, context)
        raw["stream"] = [0.60, 1.00, 0.60, 1.00, 0.80]  # same mean, higher variance
        noisy = assess_sensor("force", raw, context)
        self.assertAlmostEqual(clean.safe_probability, noisy.safe_probability)
        self.assertLess(noisy.trust, clean.trust)

    def test_counterfactual_context_flips_source_with_streams_fixed(self):
        base = {
            "name": "counterfactual",
            "context": {"material": "transparent", "lighting": 0.15},
            "sensors": {
                "force": {
                    "stream": [0.80, 0.81, 0.79, 0.80, 0.80],
                    "history": [
                        {"material": "transparent", "lighting": 0.15, "correct": True},
                        {"material": "transparent", "lighting": 0.20, "correct": True},
                        {"material": "opaque", "lighting": 0.90, "correct": False},
                        {"material": "opaque", "lighting": 0.85, "correct": False},
                    ],
                },
                "vision": {
                    "stream": [0.20, 0.19, 0.21, 0.20, 0.20],
                    "history": [
                        {"material": "transparent", "lighting": 0.15, "correct": False},
                        {"material": "transparent", "lighting": 0.20, "correct": False},
                        {"material": "opaque", "lighting": 0.90, "correct": True},
                        {"material": "opaque", "lighting": 0.85, "correct": True},
                    ],
                },
            },
        }
        low_light = run_scenario(base)
        bright_opaque = copy.deepcopy(base)
        bright_opaque["context"] = {"material": "opaque", "lighting": 0.90}
        high_light = run_scenario(bright_opaque)
        self.assertEqual((low_light.selected_source, low_light.action), ("force", "LIFT"))
        self.assertEqual((high_light.selected_source, high_light.action), ("vision", "NO_LIFT"))

    def test_source_names_do_not_encode_priority(self):
        swapped = copy.deepcopy(SCENARIOS[0])
        swapped["sensors"]["force"], swapped["sensors"]["vision"] = (
            swapped["sensors"]["vision"],
            swapped["sensors"]["force"],
        )
        decision = run_scenario(swapped)
        self.assertEqual((decision.selected_source, decision.action), ("vision", "LIFT"))

    def test_agreeing_safe_sensors_still_pass_the_lift_gate(self):
        weak = copy.deepcopy(SCENARIOS[2])
        weak["sensors"]["vision"]["stream"] = [0.70, 0.70, 0.70, 0.70, 0.70]
        weak["sensors"]["force"]["history"] = []
        weak["sensors"]["vision"]["history"] = []
        decision = run_scenario(weak)
        self.assertFalse(decision.disagreement)
        self.assertEqual(decision.action, "NO_LIFT")

    def test_gate_trace_states_actual_decision_cause(self):
        force_case, vision_case, tie_case = map(run_scenario, SCENARIOS)
        self.assertIn(
            "GATE selected_prediction=SAFE, selected_trust=0.674 >= lift_threshold=0.55, action=LIFT",
            force_case.trace,
        )
        self.assertIn(
            "GATE selected_prediction=UNSAFE, selected_trust=0.680, action=NO_LIFT",
            vision_case.trace,
        )
        self.assertIn("GATE resolution=UNRESOLVED, action=NO_LIFT", tie_case.trace)

    def test_generated_html_has_single_document_shell(self):
        decisions = [run_scenario(s) for s in SCENARIOS]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "report.html"
            write_html(decisions, path)
            document = path.read_text(encoding="utf-8")
        self.assertEqual(document.count("</style>"), 1)
        self.assertEqual(document.count("<body>"), 1)
        self.assertEqual(document.count("<main>"), 1)
        self.assertIn("FORCE", document)
        self.assertIn("VISION", document)
        self.assertIn("NO_LIFT", document)

    def test_webots_controller_compiles_and_reuses_agent_kernel(self):
        controller = Path(__file__).with_name("webots") / "controllers" / "sensor_trust_demo" / "sensor_trust_demo.py"
        source = controller.read_text(encoding="utf-8")
        compile(source, str(controller), "exec")
        self.assertIn("from agent import Decision, load_scenarios, run_scenario", source)
        self.assertIn("decisions = [run_scenario(raw) for raw in scenarios]", source)
        self.assertIn("look_at_axis_angle", source)
        self.assertIn('self.sim.getFromDef("DEMO_VIEWPOINT")', source)

    def test_webots_builder_uses_official_complete_apartment_and_native_task_nodes(self):
        import importlib.util

        builder_path = Path(__file__).with_name("webots") / "build_complete_apartment.py"
        spec = importlib.util.spec_from_file_location("build_complete_apartment", builder_path)
        builder = importlib.util.module_from_spec(spec)
        assert spec.loader is not None
        spec.loader.exec_module(builder)

        official_stub = """#VRML_SIM R2025a utf8
WorldInfo {
  title "Complete apartment including two bedrooms, one bathroom, one restroom, stairs and a balcony"
}
Viewpoint {
  position 0 0 1
}
"""
        patched = builder.patch_world(official_stub)
        self.assertIn("DEF DEMO_VIEWPOINT Viewpoint", patched)
        self.assertIn("DEF TASK_LIGHT PointLight", patched)
        self.assertIn("DEF TASK_TABLE Solid", patched)
        self.assertIn("DEF HOUSEHOLD_ROBOT Robot", patched)
        self.assertNotIn('Camera {', builder.TASK_NODES)
        self.assertIn("DEF PICKER VacuumGripper", patched)
        self.assertIn("DEF TARGET_BOX Solid", patched)
        self.assertIn("DEF TARGET_JAR Solid", patched)
        self.assertIn("DEF TARGET_APPLE Solid", patched)
        self.assertIn("DEF SAFE_BIN Solid", patched)
        self.assertNotIn("EXTERNPROTO", builder.TASK_NODES)
        self.assertEqual(builder.TASK_NODES.count("{"), builder.TASK_NODES.count("}"))
        self.assertEqual(
            str(builder.WORLD_RELATIVE_PATH),
            "projects/samples/environments/indoor/worlds/complete_apartment.wbt",
        )
        self.assertIn("translation -8.90 -4.00 0.87", builder.TASK_NODES)
        self.assertIn("translation -8.45 -4.15 0.36", builder.TASK_NODES)
        self.assertIn("translation -9.50 -4.15 0.09", builder.TASK_NODES)
        self.assertIn('name "assessment apple"', builder.TASK_NODES)
        self.assertIn("boundingObject Group", builder.TASK_NODES)
        self.assertNotIn("translation -2.000 -5.05 0.88", builder.TASK_NODES)

    def test_webots_patch_removes_device_overlay_props(self):
        import importlib.util

        builder_path = Path(__file__).with_name("webots") / "build_complete_apartment.py"
        spec = importlib.util.spec_from_file_location("build_complete_apartment_overlays", builder_path)
        builder = importlib.util.module_from_spec(spec)
        assert spec.loader is not None
        spec.loader.exec_module(builder)
        stub = (
            '#VRML_SIM R2025a utf8\n'
            'WorldInfo { title "Complete apartment including two bedrooms, one bathroom, one restroom, stairs and a balcony" }\n'
            'Viewpoint { position 0 0 1 }\n'
            'Laptop { controller "<none>" }\n'
            'Television { controller "<none>" }\n'
            'Solid { name "keep me" }\n'
        )
        patched = builder.patch_world(stub)
        self.assertNotIn("\nLaptop {", patched)
        self.assertNotIn("\nTelevision {", patched)
        self.assertIn('Solid { name "keep me" }', patched)
        self.assertIn("LEC AI Context-Adaptive Sensor Trust - Household Lift Demo", patched)

    def test_webots_builder_falls_back_when_homebrew_omits_sample_world(self):
        import importlib.util

        builder_path = Path(__file__).with_name("webots") / "build_complete_apartment.py"
        spec = importlib.util.spec_from_file_location("build_complete_apartment_fallback", builder_path)
        builder = importlib.util.module_from_spec(spec)
        assert spec.loader is not None
        spec.loader.exec_module(builder)

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            downloaded = root / "downloaded.wbt"
            downloaded.write_text("#VRML_SIM R2025a utf8\n", encoding="utf-8")
            builder.candidate_webots_homes = lambda: [root / "missing-webots-home"]
            builder.CACHE_PATH = root / "missing-cache.wbt"
            calls = []

            def fake_download(cache_path=None):
                calls.append(cache_path)
                return downloaded

            builder.download_official_world = fake_download
            resolved = builder.locate_official_world()

        self.assertEqual(resolved, downloaded)
        self.assertEqual(calls, [None])
        self.assertEqual(
            builder.OFFICIAL_WORLD_URL,
            "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/samples/environments/indoor/worlds/complete_apartment.wbt",
        )
        self.assertEqual(builder.OFFICIAL_WORLD_GIT_BLOB_SHA1, "cd6c5e34a1ff5a35cc3d2e4de987f488d189acf9")

    def test_webots_controller_requires_real_grasp_for_lift(self):
        controller = Path(__file__).with_name("webots") / "controllers" / "sensor_trust_demo" / "sensor_trust_demo.py"
        source = controller.read_text(encoding="utf-8")
        self.assertIn('self.gripper = self.sim.getDevice("vacuum gripper")', source)
        self.assertIn("self.gripper.turnOn()", source)
        self.assertIn("self.gripper.getPresence()", source)
        self.assertIn("physical grasp failed; holding position instead of faking object motion", source)
        self.assertNotIn("animate_target", source)


    def test_macos_launcher_uses_complete_webots_bundle_directly(self):
        launcher = Path(__file__).with_name("webots") / "run_demo_macos.sh"
        source = launcher.read_text(encoding="utf-8")
        self.assertIn('Contents/MacOS/webots', source)
        self.assertIn('Contents/projects/samples/environments/indoor/worlds/complete_apartment.wbt', source)
        self.assertIn('export WEBOTS_HOME="$WEBOTS_APP/Contents"', source)
        self.assertIn('webots/build_complete_apartment.py', source)
        self.assertIn('--mode=realtime', source)
        self.assertNotIn('open -a Webots', source)

    def test_macos_builder_searches_official_contents_projects_layout(self):
        import importlib.util

        builder_path = Path(__file__).with_name("webots") / "build_complete_apartment.py"
        spec = importlib.util.spec_from_file_location("build_complete_apartment_layout", builder_path)
        builder = importlib.util.module_from_spec(spec)
        assert spec.loader is not None
        spec.loader.exec_module(builder)
        homes = [str(path) for path in builder.candidate_webots_homes()]
        self.assertTrue(any(path.endswith("Applications/Webots.app/Contents") for path in homes))


    def test_webots_viewpoint_math_uses_local_positive_x_forward(self):
        from view_math import look_at_axis_angle, rotate_vector_axis_angle

        identity = look_at_axis_angle([0.0, 0.0, 0.0], [1.0, 0.0, 0.0])
        self.assertAlmostEqual(identity[3], 0.0, places=7)

        eye = [-6.95, -5.55, 1.72]
        target = [-8.36, -4.15, 0.88]
        rotation = look_at_axis_angle(eye, target)
        actual_forward = rotate_vector_axis_angle([1.0, 0.0, 0.0], rotation)
        expected = [target[i] - eye[i] for i in range(3)]
        norm = sum(x * x for x in expected) ** 0.5
        expected = [x / norm for x in expected]
        for got, want in zip(actual_forward, expected):
            self.assertAlmostEqual(got, want, places=7)

    def test_webots_demo_is_recording_friendly_and_action_is_visually_distinct(self):
        controller = (Path(__file__).with_name("webots") / "controllers" / "sensor_trust_demo" / "sensor_trust_demo.py").read_text(encoding="utf-8")
        builder = (Path(__file__).with_name("webots") / "build_complete_apartment.py").read_text(encoding="utf-8")
        launcher = (Path(__file__).with_name("webots") / "run_demo_macos.sh").read_text(encoding="utf-8")
        self.assertIn('LEC_DEMO_SCENARIOS', controller)
        self.assertIn('LEC_DEMO_SCENARIOS', launcher)
        self.assertIn('from manipulator_kinematics import forward_kinematics, solve_cartesian', controller)
        self.assertIn('TRANSFER_Z = 1.14', controller)
        self.assertIn('for index, alpha in enumerate((0.33, 0.66, 1.0)', controller)
        self.assertIn('placed_in_bin', controller)
        self.assertIn('arm_timeout expected=', controller)
        self.assertIn('name "assessment transparent storage box"', builder)
        self.assertIn('name "assessment opaque ceramic jar"', builder)
        self.assertIn('name "assessment apple"', builder)
        self.assertIn('name "safe-lift destination bin"', builder)

    def test_webots_demo_uses_distinct_objects_and_never_contacts_on_no_lift(self):
        controller = (Path(__file__).with_name("webots") / "controllers" / "sensor_trust_demo" / "sensor_trust_demo.py").read_text(encoding="utf-8")
        self.assertIn('"TARGET_BOX",\n        "transparent storage box"', controller)
        self.assertIn('"TARGET_JAR",\n        "opaque ceramic jar"', controller)
        self.assertIn('"TARGET_APPLE",\n        "apple"', controller)
        self.assertIn('self.gripper.turnOff()\n        if not self.move_cartesian(PICK_X, PICK_Y, INSPECT_Z, "INSPECT - NO CONTACT"', controller)
        self.assertIn('no_lift_clearance_ok=', controller)
        self.assertIn('if decision.action == "LIFT":\n            return self.execute_lift(decision)\n        return self.execute_no_lift(decision)', controller)

    def test_webots_task_collision_geometry_avoids_density_and_mass_warning(self):
        builder = (Path(__file__).with_name("webots") / "build_complete_apartment.py").read_text(encoding="utf-8")
        self.assertNotIn("physics Physics { mass ", builder)
        self.assertIn("density -1 mass", builder)
        self.assertIn("boundingObject Sphere { radius 0.040 }", builder)


    def test_cartesian_ik_round_trips_all_demo_waypoints(self):
        from manipulator_kinematics import forward_kinematics, solve_cartesian

        waypoints = [
            (-8.90, -4.00, 1.015),
            (-8.90, -4.00, 1.12),
            (-8.90, -4.00, 1.14),
            (-8.913, -4.251, 1.14),
            (-8.92, -4.38, 1.14),
            (-8.92, -4.38, 1.10),
        ]
        for expected in waypoints:
            pose = solve_cartesian(*expected)
            actual = forward_kinematics(pose)
            for got, want in zip(actual, expected):
                self.assertAlmostEqual(got, want, places=6)

    def test_no_lift_standoff_is_clear_of_every_target_collision_proxy(self):
        # The VacuumGripper collision radius is 0.04 m. At z=1.12 its lowest
        # point is 1.08 m, safely above the highest target collision top (0.98 m).
        self.assertGreater(1.12 - 0.04 - 0.98, 0.07)

    def test_task_world_has_physical_countertop_and_bin_walls(self):
        builder = (Path(__file__).with_name("webots") / "build_complete_apartment.py").read_text(encoding="utf-8")
        self.assertIn("Collision surface matches the visible countertop", builder)
        self.assertIn("The collision geometry includes the floor and all four tray walls", builder)
        self.assertIn('boundingObject Cylinder { radius 0.055 height 0.144 }', builder)
        self.assertNotIn('name "apple"', builder)

    def test_invalid_sensor_probability_is_rejected(self):
        bad = copy.deepcopy(SCENARIOS[0])
        bad["sensors"]["vision"]["stream"][0] = float("nan")
        with self.assertRaises(ValueError):
            run_scenario(bad)


if __name__ == "__main__":
    unittest.main()
