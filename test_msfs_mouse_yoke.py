"""Pure-logic regression tests for msfs_mouse_yoke."""

from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from msfs_mouse_yoke import (
    CONFIG_VERSION,
    Config,
    apply_deadzone,
    calculate_targets,
    load_config,
    load_config_bundle,
    load_guide_acknowledged,
    process_axis,
    save_config,
    save_config_bundle,
)


class AxisTests(unittest.TestCase):
    def test_deadzone_boundaries(self) -> None:
        self.assertEqual(apply_deadzone(0.025, 0.025), 0.0)
        self.assertEqual(apply_deadzone(-0.025, 0.025), 0.0)
        self.assertAlmostEqual(apply_deadzone(1.0, 0.025), 1.0)

    def test_axis_is_clamped(self) -> None:
        config = Config(response_exponent=1.0)
        self.assertEqual(process_axis(5.0, config), 1.0)
        self.assertEqual(process_axis(-5.0, config), -1.0)

    def test_outer_threshold_reaches_full_output_early(self) -> None:
        config = Config(
            deadzone=0.0,
            outer_threshold=0.75,
            response_exponent=1.0,
        )
        self.assertAlmostEqual(process_axis(0.375, config), 0.5)
        self.assertEqual(process_axis(0.75, config), 1.0)
        self.assertEqual(process_axis(-0.9, config), -1.0)

    def test_deadzone_to_outer_threshold_is_rescaled(self) -> None:
        config = Config(
            deadzone=0.1,
            outer_threshold=0.9,
            response_exponent=1.0,
        )
        self.assertEqual(process_axis(0.1, config), 0.0)
        self.assertAlmostEqual(process_axis(0.5, config), 0.5)
        self.assertEqual(process_axis(0.9, config), 1.0)

    def test_pitch_direction_and_full_travel(self) -> None:
        config = Config(deadzone=0.0, response_exponent=1.0)
        roll, pitch = calculate_targets(650, 450, 0, 0, config)
        self.assertEqual(roll, 1.0)
        self.assertEqual(pitch, -1.0)
        _, normal_pitch = calculate_targets(
            0, 450, 0, 0, Config(deadzone=0.0, response_exponent=1.0, mouse_down_is_pitch_up=False)
        )
        self.assertEqual(normal_pitch, 1.0)


class ConfigTests(unittest.TestCase):
    def test_validation_constrains_unsafe_values(self) -> None:
        config = Config(
            full_roll_pixels=0,
            deadzone=2.0,
            smoothing=0.0,
            output_rate_hz=0,
            outer_threshold=0.1,
        ).validated()
        self.assertEqual(config.full_roll_pixels, 100)
        self.assertEqual(config.deadzone, 0.25)
        self.assertEqual(config.smoothing, 0.01)
        self.assertEqual(config.output_rate_hz, 30)
        self.assertAlmostEqual(config.outer_threshold, 0.30)

    def test_round_trip(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "settings.json"
            expected = Config(full_roll_pixels=777, deadzone=0.1)
            self.assertIsNone(save_config(expected, path))
            actual, warning = load_config(path)
            self.assertIsNone(warning)
            self.assertEqual(actual, expected)

    def test_partial_config_uses_defaults(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "settings.json"
            path.write_text(
                json.dumps({"version": CONFIG_VERSION, "settings": {"full_roll_pixels": 800}}),
                encoding="utf-8",
            )
            config, warning = load_config(path)
            self.assertIsNone(warning)
            self.assertEqual(config.full_roll_pixels, 800)
            self.assertEqual(config.full_pitch_pixels, Config().full_pitch_pixels)

    def test_corrupt_and_wrong_version_fall_back(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "settings.json"
            path.write_text("not json", encoding="utf-8")
            config, warning = load_config(path)
            self.assertEqual(config, Config())
            self.assertIsNotNone(warning)
            path.write_text(json.dumps({"version": 999, "settings": {}}), encoding="utf-8")
            config, warning = load_config(path)
            self.assertEqual(config, Config())
            self.assertIsNotNone(warning)

    def test_presets_round_trip(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "settings.json"
            active = Config(full_roll_pixels=700)
            presets = {
                "Cessna 172": Config(deadzone=0.04, response_exponent=1.8),
                "Airliner": Config(outer_threshold=0.8, smoothing=0.15),
            }
            self.assertIsNone(save_config_bundle(active, presets, path))
            loaded, loaded_presets, warning = load_config_bundle(path)
            self.assertIsNone(warning)
            self.assertEqual(loaded, active)
            self.assertEqual(loaded_presets, presets)

    def test_version_one_settings_are_migrated(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "settings.json"
            path.write_text(
                json.dumps({"version": 1, "settings": {"deadzone": 0.08}}),
                encoding="utf-8",
            )
            config, presets, warning = load_config_bundle(path)
            self.assertIsNone(warning)
            self.assertEqual(config.deadzone, 0.08)
            self.assertEqual(config.outer_threshold, 1.0)
            self.assertEqual(presets, {})

    def test_setup_guide_acknowledgement_is_stored_outside_presets(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "settings.json"
            self.assertIsNone(
                save_config_bundle(
                    Config(),
                    {"Test aircraft": Config(response_exponent=2.0)},
                    path,
                    guide_acknowledged=True,
                )
            )
            self.assertTrue(load_guide_acknowledged(path))
            _config, presets, warning = load_config_bundle(path)
            self.assertIsNone(warning)
            self.assertEqual(presets["Test aircraft"].response_exponent, 2.0)


if __name__ == "__main__":
    unittest.main()
