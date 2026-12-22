import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from infracoop import scenario
from infracoop.infra.planner import AvoidancePlanner, PlannerParams
from infracoop.sim import Simulation


def run(key, off=()):
    params = PlannerParams()
    for k in off:
        params.features[k] = False
    sim = Simulation(scenario.build(key), planner_params=params)
    try:
        return sim.run()
    finally:
        sim.close()


class ScenarioTest(unittest.TestCase):
    def test_s1_basic_avoidance(self):
        r = run("S1")
        self.assertEqual(r["completed"], 1)
        self.assertEqual(r["mrm"], 0)
        self.assertGreater(r["min_zone_clearance"], 0.3)
        self.assertEqual(r["final_state"], "CRUISE")

    def test_s2_hold_for_oncoming(self):
        r = run("S2")
        self.assertIn("HOLD", r["states"])
        self.assertEqual(r["completed"], 1)
        self.assertGreater(r["min_oncoming_gap"], 10.0)
        self.assertGreater(r["min_zone_clearance"], 0.3)

    def test_s3_link_loss_mrm(self):
        r = run("S3")
        self.assertEqual(r["final_state"], "MRC")
        self.assertEqual(r["mrm_reason"], "NO_RESPONSE")
        self.assertLess(r["x"] + 2.3, 118.0)
        self.assertLess(abs(r["y"]), 0.2)

    def test_s4_cancel_and_resume(self):
        r = run("S4")
        self.assertEqual(r["cancelled"], 1)
        self.assertTrue(r["mrm_reason"].startswith("INFRA_CANCEL"))
        self.assertEqual(r["completed"], 1)
        self.assertGreater(r["min_worker_gap"], 1.0)


    def test_no_infra_onboard_sensor_stops(self):
        for key in ("S1", "S5"):
            sim = Simulation(scenario.build(key), infra_addr=("127.0.0.1", 47599))
            try:
                r = sim.run()
            finally:
                sim.close()
            self.assertIsNone(r["crash"])
            self.assertEqual(r["final_state"], "MRC")
            self.assertEqual(r["mrm_reason"], "ONBOARD_OBSTACLE")


class FeatureTest(unittest.TestCase):
    def test_all_on_no_violation(self):
        for key in ("S1", "S2", "S4"):
            self.assertEqual(run(key)["violations"], [], key)

    def test_road_boundary_off_falls_back_to_drivable_space(self):
        r = run("S1", ["road_boundary"])
        self.assertEqual(r["violations"], [])
        self.assertEqual(r["completed"], 1)

    def test_no_boundary_source_crashes_into_curb(self):
        r = run("S1", ["road_boundary", "drivable_space"])
        self.assertIn("min_edge_margin", r["violations"])
        self.assertEqual(r["crash"], "curb impact")
        self.assertLess(r["t"], 40.0)

    def test_drivable_space_off_hits_cones(self):
        r = run("S1", ["drivable_space"])
        self.assertIn("min_cone_gap", r["violations"])

    def test_oncoming_off_collides(self):
        r = run("S2", ["oncoming_prediction"])
        self.assertNotIn("HOLD", r["states"])
        self.assertIn("min_oncoming_gap", r["violations"])
        self.assertEqual(r["crash"], "oncoming collision")

    def test_junction_drivable_space_opens_narrow_gap(self):
        r = run("S5")
        self.assertEqual(r["violations"], [])
        self.assertEqual(r["mrm"], 0)
        self.assertEqual(r["completed"], 1)

    def test_junction_map_only_rejected_mrm(self):
        r = run("S5", ["drivable_space"])
        self.assertEqual(r["final_state"], "MRC")
        self.assertEqual(r["completed"], 0)
        self.assertEqual(r["violations"], [])

    def test_dynamics_off_rejected_by_vehicle(self):
        r = run("S1", ["dynamics_limits"])
        self.assertEqual(r["mrm_reason"], "PATH_INVALID")
        self.assertEqual(r["final_state"], "MRC")

    def test_replanning_updates_path(self):
        sim = Simulation(scenario.build("S1"))
        try:
            sim.run()
            self.assertGreater(sum(1 for m in sim.log if m["type"] == "AVOID_UPDATE"), 2)
            self.assertGreater(sim.vehicle.path_rev, 0)
        finally:
            sim.close()


class PlannerTest(unittest.TestCase):
    def test_path_clears_zone_and_returns(self):
        sc = scenario.build("S1")
        planner = AvoidancePlanner(sc["road"])
        ego = {"x": 55.0, "y": 0.0, "yaw": 0.0, "v": 5.5}
        resp, cands = planner.plan(ego, sc["zones"], [], 0.0)
        self.assertEqual(resp["status"], "PATH")
        self.assertGreater(resp["n_feasible"], 0)
        self.assertAlmostEqual(resp["points"][-1][1], 0.0, places=2)
        self.assertGreaterEqual(resp["clearance"], planner.p.static_margin)

    def test_wait_when_oncoming_conflicts(self):
        sc = scenario.build("S1")
        planner = AvoidancePlanner(sc["road"])
        ego = {"x": 90.0, "y": 0.0, "yaw": 0.0, "v": 0.0}
        onc = [{"id": 9, "kind": "VEHICLE", "x": 230.0, "y": 3.5, "vx": -8.0, "length": 4.8, "width": 1.9}]
        resp, _ = planner.plan(ego, sc["zones"], onc, 0.0)
        self.assertEqual(resp["status"], "WAIT")
        self.assertEqual(resp["reason"], "ONCOMING")
        self.assertIn(9, resp["blockers"])


if __name__ == "__main__":
    unittest.main()
