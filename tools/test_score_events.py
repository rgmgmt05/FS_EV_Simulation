import json
import math
from pathlib import Path
import unittest

from course_route import waypoints
from score_events import WHEELS, course_observations, score


def row(t, x, y, speed=10, power=1000):
    return {
        "time_s": t, "x_m": x, "y_m": y, "speed_mps": speed, "pack_power_w": power,
        "soc": 0.8, "pack_voltage_v": 350, "pack_current_a": 20,
        "pack_temp_c": 30, "motor_temp_c": 50, "inverter_temp_c": 45,
    }


def skidpad(sides):
    radius = 9.125
    samples = [row(0, 0, -4)]
    for side in sides:
        initial = math.pi if side == 1 else 0
        for i in range(72):
            angle = initial - side * i * 2 * math.pi / 72
            samples.append(row(len(samples) * 0.1, side * radius + radius * math.cos(angle),
                               radius * math.sin(angle)))
    samples.extend([row(len(samples) * 0.1, 0, 0), row(len(samples) * 0.1 + 1, 0, 10)])
    return samples


def circuit(laps):
    route = [(2, 0), (10, 0), (10, 5), (0, 5), (-2, 5), (-2, 0)]
    return [row(i, x, y) for i, (x, y) in enumerate([(-2, 0), *(route * laps), (2, 0)])]


def event_config(event):
    return {
        "event": event,
        "start_gate": "start",
        "gates": {
            "start": {"center_m": [0, 0], "forward": [1, 0], "half_width_m": 1},
            "out": {"center_m": [5, 0], "forward": [1, 0], "half_width_m": 1},
            "back": {"center_m": [5, 5], "forward": [-1, 0], "half_width_m": 1},
        },
        "lap_gates": ["out", "back", "start"],
        "laps": 2,
        "limits": {
            "soc_min": 0.3, "voltage_min_v": 250,
            "discharge_current_max_a": 180, "regen_current_min_a": -50,
            "pack_temp_max_c": 55, "motor_temp_max_c": 100, "inverter_temp_max_c": 85,
            "power_max_w": 80000, "energy_max_j": 50000,
        },
    }


class EventTests(unittest.TestCase):
    def test_interpolates_75_m_speed_and_energy_from_rest(self):
        trace = [row(10, 100, 20, 0, 0), row(12, 100, 70, 30, 1000),
                 row(14, 100, 120, 40, 3000)]
        result = score(trace, {"event": "acceleration", "heading_deg": 90})
        self.assertAlmostEqual(result["time_75m_s"], 3)
        self.assertAlmostEqual(result["terminal_speed_mps"], 35)
        self.assertAlmostEqual(result["net_pack_energy_j"], 2500)

    def test_acceleration_not_reached_and_rolling_start(self):
        self.assertEqual(score([row(0, 0, 0, 0), row(2, 74, 60)],
                               {"event": "acceleration"})["status"], "DNF")
        with self.assertRaisesRegex(ValueError, "at rest"):
            score([row(0, 0, 0, 0.2), row(2, 90, 0)], {"event": "acceleration"})

    def test_skidpad_timed_laps_and_exit(self):
        result = score(skidpad((1, 1, -1, -1)), {"event": "skidpad"})
        self.assertEqual(result["status"], "COMPLETE")
        self.assertAlmostEqual(result["timed_right_s"], 7.2)
        self.assertAlmostEqual(result["timed_left_s"], 7.2)
        self.assertAlmostEqual(result["elapsed_s"], 7.2)

    def test_skidpad_wrong_order_and_missing_exit(self):
        self.assertEqual(score(skidpad((1, 1, 1, -1, -1)), {"event": "skidpad"})["status"],
                         "INVALID_COURSE")
        self.assertEqual(score(skidpad((1, 1, -1, -1))[:-1], {"event": "skidpad"})["status"], "DNF")

    def test_autocross_lap_completion_and_distinct_cone_penalty(self):
        config = event_config("autocross")
        config["cones"] = [{"id": "c1", "center_m": [4, 0], "envelope_radius_m": 0.1}]
        config["cone_penalty_s"] = 2
        result = score(circuit(2), config)
        self.assertEqual(result["status"], "COMPLETE")
        self.assertEqual(result["lap_times_s"], [6, 6])
        self.assertEqual(result["cone_hits"], ["c1"])
        self.assertEqual(result["elapsed_s"], 12)
        self.assertEqual(result["penalized_s"], 14)
        self.assertEqual(score(circuit(1), config)["status"], "DNF")

    def test_endurance_range_checks_and_lap_count(self):
        config = event_config("endurance")
        config["nominal_lap_distance_m"] = 34
        samples = circuit(2)
        result = score(samples, config)
        self.assertEqual(result["status"], "COMPLETE")
        self.assertEqual(result["net_pack_energy_j"], 12000)
        self.assertEqual(result["lap_net_pack_energy_j"], [6000, 6000])
        self.assertEqual(result["completed_nominal_distance_m"], 68)
        self.assertEqual(result["travel_distance_m"], 68)
        samples[2]["motor_temp_c"] = 110
        config["limits"]["energy_max_j"] = 10000
        result = score(samples, config)
        self.assertEqual(result["status"], "LIMIT_VIOLATION")
        self.assertEqual(result["limit_violations"], ["motor_temp_max_c", "energy_max_j"])

    def test_endurance_overvoltage_is_detected(self):
        config = event_config("endurance")
        config["limits"]["voltage_max_v"] = 415
        samples = circuit(2)
        samples[3]["pack_voltage_v"] = 420
        result = score(samples, config)
        self.assertEqual(result["status"], "LIMIT_VIOLATION")
        self.assertEqual(result["limit_violations"], ["voltage_max_v"])

    def test_generated_route_orders_skidpad_and_lowers_speed_to_zero(self):
        config = {"event": "skidpad"}
        route = waypoints(config, 6, 2)
        self.assertEqual(route[0][0], 0)
        self.assertEqual(route[-1][3], 0)
        self.assertTrue(all(a[0] < b[0] for a, b in zip(route, route[1:])))
        ideal = [row(s / 6, x, y, speed) for s, x, y, speed in route]
        result = score(ideal, config)
        self.assertEqual(result["status"], "COMPLETE")
        self.assertAlmostEqual(result["timed_right_s"], result["timed_left_s"])

    def test_synthetic_autocross_route_crosses_the_gates_in_order(self):
        source = Path(__file__).resolve().parents[1] / "config/events/autocross-synthetic.json"
        config = json.loads(source.read_text(encoding="utf-8"))
        config.pop("wheel_envelope_radius_m")
        route = waypoints(config, 6, 2)
        ideal = [row(s / 6, x, y, speed) for s, x, y, speed in route]
        result = score(ideal, config)
        self.assertEqual(result["status"], "COMPLETE")
        self.assertEqual(result["gates_completed"], 5)
        self.assertEqual(result["off_course_samples"], 0)

    def test_wheel_clearance_and_cone_sweep_see_outside_the_body_reference(self):
        samples = [row(0, 0, 0), row(1, 4, 0)]
        config = {"centerline_m": [(0, 0), (4, 0)], "centerline_half_width_m": 1.05,
                  "wheel_envelope_radius_m": 0.1, "cone_penalty_s": 2,
                  "cones": [{"id": "right", "center_m": [2, 1], "envelope_radius_m": 0.1,
                             "marker_radius_m": 0.12}]}
        for sample in samples:
            for corner in WHEELS:
                sample[f"{corner}_x_m"] = sample["x_m"]
                sample[f"{corner}_y_m"] = 1 if corner == "fr" else 0
        result = course_observations(samples, config)
        self.assertEqual(result["off_course_samples"], 0)
        self.assertEqual(result["wheel_envelope_outside_samples"], 2)
        self.assertEqual(result["wheel_envelope_outside_by_corner"], {"fl": 0, "fr": 2, "rl": 0, "rr": 0})
        self.assertEqual(result["wheel_cone_hits"], ["right"])
        self.assertEqual(result["cone_penalty_s"], 2)

    def test_route_rejects_invalid_speed_and_an_open_circuit(self):
        with self.assertRaisesRegex(ValueError, "positive"):
            waypoints({"event": "acceleration"}, 0, 2)
        with self.assertRaisesRegex(ValueError, "closed"):
            waypoints({"event": "autocross", "centerline_m": [[0, 0], [3, 0], [3, 3]]}, 5, 2)

    def test_shortcut_and_invalid_time_grid(self):
        config = event_config("autocross")
        trace = [row(0, -2, 0), row(1, 1, 0), row(2, -1, 0), row(3, 1, 0)]
        self.assertEqual(score(trace, config)["status"], "INVALID_COURSE")
        trace[2]["time_s"] = 1
        with self.assertRaisesRegex(ValueError, "increasing"):
            score(trace, config)


if __name__ == "__main__":
    unittest.main()
