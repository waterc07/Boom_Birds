"""Feed synthetic nadir observations to bb_tag_replay, then replay the recorded ticks."""
import argparse
import json
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1] / "onboard"


def coreCommand(binaryDir, output, mission):
    return [binaryDir / "bb_core", "--mode", "replay", "--config", root / "config/runtime/replay.yaml",
            "--mission", root / f"config/missions/{mission}.yaml", "--output-dir", output,
            "--tag-camera", root / "config/calibration/sim_nadir.yaml"]


def runCase(binaryDir, output, marker, fault, core=False, mission="tag_takeoff_land"):
    caseDir = output / fault
    caseDir.mkdir(parents=True)
    command = [binaryDir / "bb_tag_replay", root / "config/missions/tag_takeoff_land.yaml",
               root / "config/calibration/sim_nadir.yaml"]
    if core:
        command = coreCommand(binaryDir, caseDir, mission)
    position = [0., 0., 0.]
    velocity = [0., 0., 0.]
    yaw = 0.
    mode = "manual"
    landed = "ground"
    armed = False
    phases = []
    actions = []
    inputs = []
    decisions = []
    with subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True) as task:
        for tick in range(2250):
            now = tick * 20_000_000
            height = position[2]
            row = dict(timeNs=now, epoch=1, bootEpoch=1, sessionId=1, statusTimeNs=now, poseTimeNs=now,
                       connected=True, armed=armed, mode=mode, landed=landed, positionEnuM=position,
                       velocityEnuMps=velocity, yawEnuRad=yaw, navigationValid=True, yawValid=True,
                       sensorsReady=True, landingInputsReady=True, alignmentValid=True, sending=True)
            # Project a level square using the corner order and measured pixel extent from bb_vision.
            if height >= 0.2:
                scale = 0.20 / height
                corners = [[319.5 + (x - 319.5) * scale, 239.5 + (y - 239.5) * scale]
                           for x, y in marker["corners"]]
                tag = dict(marker, source="down", detector="april_tag", sampleTimestampNs=now, corners=corners)
                row.update(rangeM=height, rangeTimeNs=now, detections=[tag])
                if fault == "wrongId":
                    tag["tagId"] += 1
                elif fault == "noRange":
                    del row["rangeM"]
                elif fault == "late":
                    tag["sampleTimestampNs"] -= 200_000_000
                elif fault == "duplicate":
                    row["detections"].append(tag)
                elif fault == "lost" and "TAG_DESCEND" in phases:
                    del row["detections"]
            if fault == "offboardLost" and "HOLD" in phases:
                row["mode"] = "manual"
            text = json.dumps(row) + "\n"
            inputs.append(text)
            task.stdin.write(text)
            task.stdin.flush()
            response = task.stdout.readline()
            decisions.append(response)
            decision = json.loads(response)
            if not phases or phases[-1] != decision["phase"]:
                phases.append(decision["phase"])
            actions.extend(action for action in decision["actions"] if action != "hold_setpoint")
            if decision["state"] in ("COMPLETE", "FAULT_LATCHED"):
                break
            # Ideal reference follower. Native landing acknowledgement is a separate feedback sample.
            if "offboard" in decision["actions"]:
                mode = "offboard"
            if "arm" in decision["actions"]:
                armed, landed = True, "air"
            if "land" in decision["actions"]:
                mode = "auto:land"
            if "disarm" in decision["actions"]:
                armed = False
            if mode == "auto:land":
                position[2] = max(0., position[2] - 0.004)
                velocity = [0., 0., -0.2 if position[2] else 0.]
                if not position[2]:
                    landed = "ground"
            elif "target" in decision and "hold_setpoint" in decision["actions"]:
                position, velocity = decision["target"], decision["velocity"]
                yaw = decision["yaw"]
        task.stdin.close()
        result = task.wait(timeout=10)
    trace = "".join(inputs)
    recorded = "".join(decisions)
    (caseDir / "ticks.jsonl").write_text(trace)
    (caseDir / "decisions.jsonl").write_text(recorded)
    replay = subprocess.run(command, text=True, input=trace, capture_output=True, timeout=30)
    if replay.returncode != result or replay.stdout != recorded:
        raise RuntimeError(f"{fault} replay diverged")
    if core:
        if "sink=recording" not in replay.stderr or f"ticks={len(inputs)} " not in replay.stderr:
            raise RuntimeError(replay.stderr)
        expectedSession = "COMPLETE" if fault == "normal" else "FAULT_LATCHED"
        if f"session={expectedSession}" not in replay.stderr:
            raise RuntimeError(replay.stderr)
    print(mission, "core" if core else "standalone", fault, result, decision["state"], phases, decision["reason"], len(inputs), flush=True)
    if fault == "normal":
        if (result != 0 or decision["state"] != "COMPLETE" or "TAG_DESCEND" not in phases
                or "land" not in actions or armed):
            raise RuntimeError("tag task did not complete")
    else:
        expected = {"lost": "task_tag_lost", "offboardLost": "manual_mode"}.get(fault, "task_stage_timeout")
        if (result != 1 or decision["state"] != "FAULT_LATCHED" or decision["reason"] != expected
                or "cancel" not in actions or "PX4_FINAL_LAND" in phases):
            raise RuntimeError(f"unexpected {fault} outcome")
        if ("land" in actions) != (fault != "offboardLost"):
            raise RuntimeError(f"{fault} changed the existing landing request policy")


def checkImages(args):
    import cv2
    import numpy as np

    frames = args.out / "frames"
    frames.mkdir()
    camera = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    drawMarker = getattr(cv2.aruco, "generateImageMarker", None) or cv2.aruco.drawMarker
    ticks = frames / "input.jsonl"
    imageCount = 0
    with ticks.open("x") as stream:
        for line in (args.out / "tag_takeoff_land/normal/ticks.jsonl").read_text().splitlines():
            row = json.loads(line)
            if row.pop("detections", None):
                # Render the 12 cm plate from range, without passing corners or a target to either process.
                side = 2 * round(0.12 * 400 / row["rangeM"] / 2)
                imagePath = frames / f"tag-{side}.png"
                if not imagePath.exists():
                    image = np.full((480, 640), 255, np.uint8)
                    left, top = (640 - side) // 2, (480 - side) // 2
                    image[top:top + side, left:left + side] = drawMarker(camera, 7, side)
                    if not cv2.imwrite(str(imagePath), image):
                        raise RuntimeError(f"cannot write {imagePath}")
                row.update(imagePath=str(imagePath.resolve()), imageTimeNs=row["poseTimeNs"])
                imageCount += 1
            print(json.dumps(row), file=stream)
    command = coreCommand(args.bin, frames, "tag_takeoff_land")
    with ticks.open() as stream, subprocess.Popen(
            [args.bin / "bb_vision", "--replay-down"], stdin=stream, stdout=subprocess.PIPE) as vision:
        replay = subprocess.run(command, stdin=vision.stdout, capture_output=True, timeout=60)
        vision.stdout.close()
        if vision.wait(timeout=10) != 0 or replay.returncode != 0:
            raise RuntimeError(f"image pipeline failed: {replay.stderr!r}")
    (frames / "decisions.jsonl").write_bytes(replay.stdout)
    decisions = [json.loads(line) for line in replay.stdout.splitlines()]
    fixes = sum(row["fix"] for row in decisions)
    if not fixes or fixes != imageCount or decisions[-1]["state"] != "COMPLETE":
        raise RuntimeError(f"accepted {fixes}/{imageCount} images; terminal {decisions[-1]}")
    print("images", imageCount, "fixes", fixes, decisions[-1]["state"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bin", type=Path)
    parser.add_argument("out", type=Path, nargs="?")
    parser.add_argument("--images", action="store_true", help="test the image pipe using Python OpenCV ArUco")
    args = parser.parse_args()
    if args.out is None:
        with tempfile.TemporaryDirectory(prefix="bb-verify-") as folder:
            args.out = Path(folder)
            verify(args)
    else:
        args.out.mkdir(parents=True)
        verify(args)


def verify(args):
    sample = subprocess.check_output([args.bin / "bb_vision", "--self-test"], text=True)
    (args.out / "vision.json").write_text(sample)
    marker = json.loads(sample)["detections"][0]
    for case in ("normal", "wrongId", "noRange", "late", "duplicate", "lost", "offboardLost"):
        runCase(args.bin, args.out, marker, case)
    cases = ("normal", "wrongId", "noRange", "late", "duplicate", "lost", "offboardLost")
    for mission in ("tag_takeoff_land", "tag_forward_land", "tag_return_turn"):
        for case in cases if mission == "tag_takeoff_land" else ("normal",):
            runCase(args.bin, args.out / mission, marker, case, core=True, mission=mission)
    if args.images:
        checkImages(args)


if __name__ == "__main__":
    main()
