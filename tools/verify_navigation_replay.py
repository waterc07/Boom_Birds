"""Check simulation/replay parity, observation-only recovery and explicit closed-loop recovery."""
import argparse
import json
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1] / "onboard"


def readLines(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def run(binary, args, out, expected):
    with out.with_suffix(".log").open("x") as log:
        completed = subprocess.run([binary, *args, "--output-dir", out], timeout=60, stdout=log,
                                   stderr=subprocess.STDOUT)
    if completed.returncode != expected:
        # CTest 在退出时会清理临时目录，把进程末尾的错误保留在测试报告里。
        tail = out.with_suffix(".log").read_text(errors="replace")[-4096:]
        raise RuntimeError(f"{out} exited {completed.returncode}, expected {expected}\n{tail}")


def compareOutputs(sim, replay, scenario):
    original = json.loads((sim / "simulation-summary.json").read_text())
    repeated = json.loads((replay / "replay-summary.json").read_text())
    commands = readLines(sim / "commands.jsonl")
    copied = readLines(replay / "commands.jsonl")
    require(original["evaluator"]["collisionSamples"] == 0, f"{scenario} collision")
    require(original["counters"] == repeated["counters"], f"{scenario} counters differ")
    require(len(commands) == len(copied) > 0, f"{scenario} command counts differ")
    for actual, expected in zip(copied, commands):
        require(actual.pop("sink") == "recording" and expected.pop("sink") == "simulation", "wrong sink")
        require(actual == expected, f"{scenario} command mismatch at {actual['timeNs']}")
    return original, repeated, commands


def pairedRun(binDir, out, scenario, mission, library):
    sim = out / scenario
    replay = out / (scenario + "-replay")
    common = ["--mission", mission]
    if library:
        common += ["--ego-library", library]
    blocked = scenario == "blocked_waypoint"
    run(binDir / "bb_simulation", ["--config", root / "config/runtime/simulation.yaml",
        "--scenario", root / "config/scenarios" / (scenario + ".yaml"), *common], sim, 1 if blocked else 0)
    replayArgs = ["--config", root / "config/runtime/replay.yaml", "--speed", "0",
                  "--replay-file", sim / "replay.jsonl", *common]
    run(binDir / "bb_replay", replayArgs, replay, 3 if blocked else 0)
    original, repeated, commands = compareOutputs(sim, replay, scenario)
    counts = repeated["counters"]
    state = "FAULT_LATCHED" if blocked else "COMPLETE"
    for record in (original, repeated):
        require(record["session"]["state"] == state, f"{scenario} wrong terminal state")
        if blocked:
            require(record["mission"]["reason"] == "avoidance_return_requested", "wrong fault")
    if scenario == "detour":
        require(counts["detourPlans"] > 0 and counts["detourWaypointsReached"] > 0, "no bypass")
    if blocked and library:
        require(counts["detourRequests"] == 3 and not counts["detourPlans"], "wrong retry budget")
    print(scenario, state, len(commands), counts["detourRequests"], counts["detourPlans"],
          counts["detourWaypointsReached"], flush=True)
    return replayArgs


def checkRecovery(binary, out, replayArgs):
    original = (out / "hover-replay/commands.jsonl").read_bytes()
    geometry = dict(home=[0, 0], entry=[1, 0], approach=[0.5, 0], dockZ=0, cruiseZ=0.8,
                    homeYawRad=0, shortRoute=False)
    for case in ("impact", "vioLost", "quietTimeout", "noImu", "relock"):
        samples = []
        window = range(110, 650) if case == "relock" else range(330, 400)
        for tick in window:
            row = dict(timeNs=tick * 20_000_000, flow=True, rangeM=0.8)
            if case == "relock":
                row.update(vioLost=tick == 110, probeReady=tick >= 290,
                           relockReady=tick >= 560, vioRecovered=tick >= 560)
            if case == "vioLost" and tick == 330:
                row.update(vioLost=True)
            if case == "impact" or (case == "quietTimeout" and tick == 330):
                row.update(accelMps2=[0, 0, 42. if tick == 330 else 9.81], gyroRadps=[0, 0, 0])
            samples.append(row)
        evidence = out / (case + ".json")
        evidence.write_text(json.dumps({"schema": "bb.recovery.v1", "epoch": 1, "geometry": geometry,
                                       "samples": samples}))
        folder = out / case
        run(binary, [*replayArgs, "--recovery-file", evidence], folder, 0)
        require((folder / "commands.jsonl").read_bytes() == original, case + " changed flight commands")
        events = readLines(folder / "recovery.jsonl")
        phases = [event["phase"] for event in events]
        print(case, phases, [event["reason"] for event in events], flush=True)
        if case == "impact":
            require(phases[:3] == ["stabilize", "brake", "settle"] and events[0]["returnRequested"], case)
        elif case == "vioLost":
            require(phases[:2] == ["brake", "settle"] and events[0]["resetRequested"], case)
        elif case == "relock":
            require(phases[:4] == ["brake", "settle", "probe", "back_entry"] and events[3]["reason"] == "vio_map", case)
        elif case == "quietTimeout":
            require(events[-1]["reason"] == "shock_aiding_timeout" and events[-1]["abort"], case)
        else:
            require(not events, "missing IMU produced an event")


def checkActiveRecovery(binDir, out, mission, case):
    geometry = dict(home=[0, 0], entry=[0.34, 0], approach=[0.14, 0], dockZ=0, cruiseZ=0.8,
                    homeYawRad=0, shortRoute=False)
    samples = []
    for tick in range(330, 1600):
        row = dict(timeNs=tick * 20_000_000, flow=True, fix=True, tag=True, coupled=True,
                   probeReady=True, relockReady=True, vioRecovered=True)
        if case == "impact":
            row.update(accelMps2=[0, 0, 42.0 if tick == 330 else 9.81], gyroRadps=[0, 0, 0])
        else:
            row.update(vioLost=tick == 330)
        samples.append(row)
    name = case + "-control"
    evidence = out / (name + ".json")
    evidence.write_text(json.dumps(dict(schema="bb.recovery.v1", epoch=1, geometry=geometry,
                                        rangeSource="simulated_nadir", samples=samples)))
    sim, replay = out / name, out / (name + "-replay")
    common = ["--mission", mission, "--apply-recovery", "--recovery-file"]
    run(binDir / "bb_simulation", ["--config", root / "config/runtime/simulation.yaml",
        "--scenario", root / "config/scenarios/hover.yaml", "--duration-s", "32", *common, evidence], sim, 0)
    replayArgs = ["--config", root / "config/runtime/replay.yaml", "--speed", "0",
                  "--replay-file", sim / "replay.jsonl", *common]
    run(binDir / "bb_replay", [*replayArgs, sim / "recovery-input.yaml"], replay, 0)
    original, repeated, commands = compareOutputs(sim, replay, case)
    require(original["criteria"]["allMet"], name + " did not land and disarm")
    require(repeated["session"]["state"] == "COMPLETE", name + " replay incomplete")
    events = readLines(sim / "recovery.jsonl")
    require(events == readLines(replay / "recovery.jsonl"), name + " changed recovery transitions")
    phases = [event["phase"] for event in events]
    expected = ["brake", "settle", "probe", "back_entry", "home", "align", "descend", "touch", "cut", "complete"]
    if case == "impact":
        expected.insert(0, "stabilize")
    require(list(dict.fromkeys(phases)) == expected and phases[-1] == "complete", name + str(phases))
    print(name, phases, len(commands), original["timing"]["simulatedDurationS"], flush=True)


def checkTagSimulation(binDir, out):
    for name, scene, targetX in (("tag_takeoff_land", "tag_home", 0.0),
                                ("tag_forward_land", "tag_forward", 1.0),
                                ("tag_return_turn", "tag_home", 0.0)):
        common = ["--mission", root / f"config/missions/{name}.yaml",
                  "--tag-camera", root / "config/calibration/sim_nadir.yaml"]
        simArgs = ["--config", root / "config/runtime/simulation.yaml", *common, "--scenario"]
        sim, replay = out / name, out / (name + "-replay")
        run(binDir / "bb_simulation", [*simArgs, root / f"config/scenarios/{scene}.yaml"], sim, 0)
        replayArgs = ["--config", root / "config/runtime/replay.yaml", "--speed", "0",
                      "--replay-file", sim / "replay.jsonl", *common, "--tag-frames"]
        run(binDir / "bb_replay", [*replayArgs, sim / "tag-frames.jsonl"], replay, 0)
        original, repeated, commands = compareOutputs(sim, replay, name)
        require(original["criteria"]["allMet"] and repeated["session"]["state"] == "COMPLETE", name)
        frames = readLines(sim / "tag-frames.jsonl")
        nativeAt = next(frame["timeNs"] for frame in frames if frame["nativeLand"])
        require(any("corners" in frame for frame in frames), "no projected marker")
        require(commands[-1]["timeNs"] < nativeAt, "continued setpoints after native land")
        x, y, z = original["plant"]["truth"]["positionEnuM"]
        require(abs(x - targetX) < 0.05 and abs(y) < 0.05 and z == 0, "landed outside the marker")
        print(name, len(commands), original["timing"]["simulatedDurationS"], x, y, flush=True)
        if name == "tag_forward_land":
            missed = out / "wrong-location"
            run(binDir / "bb_simulation", [*simArgs, root / "config/scenarios/tag_home.yaml"], missed, 1)
            result = json.loads((missed / "simulation-summary.json").read_text())
            require(result["mission"]["reason"] == "task_tag_acquire_timeout", "wrong marker accepted")
            run(binDir / "bb_replay", replayArgs[:-3], out / "missing-sidecar", 2)
            invalid = out / "invalid-frames.jsonl"
            invalid.write_text((json.dumps(frames[0]) + "\n") * 2)
            run(binDir / "bb_replay", [*replayArgs, invalid], out / "invalid-sidecar", 2)


def injectLoss(binary, out, replayArgs):
    events = readLines(out / "detour/replay.jsonl")
    for case in ("telemetry", "offboard", "tmf"):
        fixture = out / (case + ".jsonl")
        with fixture.open("x") as f:
            for event in events:
                if event.get("availableTimeNs", 0) >= 7_000_000_000:
                    if case == "tmf" and event["kind"] == "tmf_raw_frame":
                        continue
                    if event["kind"] == "vehicle_telemetry":
                        if case == "telemetry":
                            continue
                        if case == "offboard":
                            event = dict(event, offboard=False)
                print(json.dumps(event), file=f)
        args = replayArgs.copy()
        args[args.index("--replay-file") + 1] = fixture
        folder = out / case
        run(binary, args, folder, 3 if case == "tmf" else 1)
        summary = json.loads((folder / "replay-summary.json").read_text())
        reason = summary["mission"]["reason"]
        print(case, reason, flush=True)
        require(summary["session"]["state"] == "FAULT_LATCHED", case)
        if case == "tmf":
            # The recorded vehicle keeps moving after the replay starts braking. Its last disarm
            # cannot complete a frozen mission. Do not treat this as a closed-loop plant result.
            require(summary["counters"]["detourWaypointsReached"] == 0, "stale TMF advanced a detour")
            require(summary["counters"]["avoidanceStops"] > 1500, "guard did not hold")
            require(summary["exitReason"] == "runtime_fault_on_final_batch" and reason == "unexpected_disarm", reason)
        else:
            require(reason == {"telemetry": "telemetry_timeout", "offboard": "offboard_lost"}[case], reason)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bin", type=Path)
    parser.add_argument("out", type=Path, nargs="?")
    parser.add_argument("--ego-library", type=Path)
    args = parser.parse_args()
    if args.out is None:
        with tempfile.TemporaryDirectory(prefix="bb-verify-") as folder:
            args.out = Path(folder)
            verify(args)
    else:
        args.out.mkdir(parents=True)
        verify(args)


def verify(args):
    missions = root / "config/missions"
    checkTagSimulation(args.bin, args.out)
    hover = pairedRun(args.bin, args.out, "hover", missions / "hover.yaml", None)
    pairedRun(args.bin, args.out, "obstacle", missions / "hover.yaml", None)
    pairedRun(args.bin, args.out, "route_hover", root / "tests/fixtures/missions/legacy_route_hover.json", None)
    pairedRun(args.bin, args.out, "blocked_waypoint", missions / "waypoint.yaml", args.ego_library)
    checkRecovery(args.bin / "bb_replay", args.out, hover)
    for case in ("vioLost", "impact"):
        checkActiveRecovery(args.bin, args.out, missions / "hover.yaml", case)
    if args.ego_library:
        detour = pairedRun(args.bin, args.out, "detour", missions / "detour.yaml", args.ego_library)
        injectLoss(args.bin / "bb_replay", args.out, detour)


if __name__ == "__main__":
    main()
