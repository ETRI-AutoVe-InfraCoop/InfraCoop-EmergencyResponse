import argparse
import json
import sys

from infracoop import __version__, scenario
from infracoop.infra.planner import FEATURES, PlannerParams
from infracoop.link import Link, parse_addr


def main(argv=None):
    ap = argparse.ArgumentParser(prog="InfraCoop-EmergencyResponse",
                                 description="Infrastructure-cooperative emergency response for automated vehicles - construction-zone avoidance over two-way V2I")
    ap.add_argument("--role", choices=["all", "vehicle", "infra"], default="all",
                    help="all: vehicle + infrastructure in one process / vehicle: vehicle (UI) / infra: RSU edge server")
    ap.add_argument("--scenario", default="S1", help="S1 | S2 | S3 | S4 | S5")
    ap.add_argument("--scenario-file", help="custom scenario JSON")
    ap.add_argument("--infra", default=None, help="vehicle role: RSU address host:port")
    ap.add_argument("--bind", default="0.0.0.0:47100", help="infra role: listen address host:port")
    ap.add_argument("--vehicle-bind", default="0.0.0.0:0", help="vehicle role: vehicle listen address")
    ap.add_argument("--headless", action="store_true", help="run without UI and print the result")
    ap.add_argument("--all", action="store_true", help="with --headless: run all built-in scenarios")
    ap.add_argument("--disable", default="",
                    help="planner features to disable (comma separated): " + ",".join(FEATURES))
    ap.add_argument("--speed", type=int, default=2, help="initial UI playback speed")
    ap.add_argument("--autostart", action="store_true")
    ap.add_argument("--list", action="store_true", help="list scenarios")
    ap.add_argument("--screenshot")
    ap.add_argument("--at", type=float, default=0.0)
    ap.add_argument("--version", action="version", version=__version__)
    a = ap.parse_args(argv)

    if a.list:
        for k, v in scenario.SCENARIOS.items():
            print("%s  %s\n    %s" % (k, v["name"], v["desc"]))
        return 0

    sc = scenario.load_file(a.scenario_file) if a.scenario_file else scenario.build(a.scenario)
    disabled = [k.strip() for k in a.disable.split(",") if k.strip()]
    bad = [k for k in disabled if k not in FEATURES]
    if bad:
        ap.error("unknown feature: %s (available: %s)" % (",".join(bad), ",".join(FEATURES)))
    params = PlannerParams()
    for k in disabled:
        params.features[k] = False

    if a.role == "infra":
        from infracoop.infra.edge import InfraEdge, run_forever
        bind = parse_addr(a.bind, "0.0.0.0")
        link = Link("INFRA", bind)
        edge = InfraEdge(sc, link, params, events=lambda t, who, text: print("[%7.2f] %s" % (t, text), flush=True))
        print("RSU edge server listening on %s:%d  (scenario %s)" % (link.addr[0], link.addr[1], sc["name"]), flush=True)
        run_forever(edge)
        return 0

    infra_addr = parse_addr(a.infra) if (a.role == "vehicle" and a.infra) else None

    if a.headless:
        from infracoop.sim import Simulation
        keys = list(scenario.SCENARIOS) if a.all else [None]
        results = []
        for k in keys:
            s = scenario.build(k) if k else sc
            sim = Simulation(s, infra_addr=infra_addr, vehicle_bind=parse_addr(a.vehicle_bind, "0.0.0.0")
                             if infra_addr else ("127.0.0.1", 0), planner_params=params)
            res = sim.run(pace=a.speed if infra_addr else None)
            sim.close()
            results.append(res)
            if not a.all:
                for e in sim.log:
                    print("%7.2f %-5s %-15s %s%s" % (e["t"], e["who"], "" if e["type"] == "EVENT" else e["type"],
                                                    e["text"], " (LOST)" if e["lost"] else ""))
            print(json.dumps(res, ensure_ascii=False))
        return 0

    from infracoop import ui
    key = a.scenario if a.scenario in scenario.SCENARIOS else "S1"
    ui.run(key, infra_addr, a.speed, a.autostart, a.screenshot, a.at, disabled)
    return 0


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        try:
            sys.stdout.reconfigure(encoding="utf-8")
        except Exception:
            pass
    sys.exit(main())
