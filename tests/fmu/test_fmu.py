"""Checks dist-fmu/PhoneMotionEKF.fmu with FMPy, an independent FMI tool.

    python -m pip install fmpy
    python scripts/build_fmu.py --cc gcc
    python tests/fmu/test_fmu.py
"""
import json
import math
import os
import shutil
import sys
import tempfile

import numpy as np
from fmpy import extract, read_model_description, simulate_fmu
from fmpy.fmi2 import FMU2Slave
from fmpy.validation import validate_fmu

HERE = os.path.dirname(os.path.abspath(__file__))
FMU = os.environ.get("FMU", os.path.join(HERE, "..", "..", "dist-fmu", "PhoneMotionEKF.fmu"))
OUTPUTS = ([f"position[{i}]" for i in (1, 2, 3)] + [f"velocity[{i}]" for i in (1, 2, 3)]
           + [f"quaternion[{i}]" for i in (1, 2, 3, 4)] + [f"gyroBias[{i}]" for i in (1, 2, 3)]
           + ["heightStd", "headingStd", "tiltStd"])


def roll_deg(w, x, y, z):
    return math.degrees(math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))


def check(condition, message):
    print(("PASS " if condition else "FAIL ") + message)
    if not condition:
        check.failed = True


check.failed = False


def main():
    # 1. The package and its modelDescription.xml follow the standard.
    problems = validate_fmu(FMU)
    check(not problems, "FMPy validation: " + ("no problems" if not problems else "; ".join(problems)))

    md = read_model_description(FMU)
    kinds = {c: sum(v.causality == c for v in md.modelVariables) for c in ("input", "parameter", "output")}
    check(md.fmiVersion == "2.0" and md.coSimulation is not None and md.modelExchange is None,
          "FMI 2.0 Co-Simulation only")
    check(kinds == {"input": 12, "parameter": 25, "output": 25},
          f"variables: {kinds['input']} inputs, {kinds['parameter']} parameters, {kinds['output']} outputs")
    vr = {v.name: v.valueReference for v in md.modelVariables}

    # 2. Same numbers as the WebAssembly build used by the apps, step by step.
    with open(os.path.join(HERE, "reference.json")) as f:
        reference = json.load(f)
    unzipdir = extract(FMU, unzipdir=tempfile.mkdtemp(prefix="slam_phone-fmu-test-"))
    try:
        fmu = FMU2Slave(guid=md.guid, unzipDirectory=unzipdir, modelIdentifier=md.coSimulation.modelIdentifier,
                        instanceName="reference")
        fmu.instantiate()
        fmu.setupExperiment(startTime=0.0)
        fmu.enterInitializationMode()
        fmu.exitInitializationMode()
        input_names = ([f"accel[{i}]" for i in (1, 2, 3)] + [f"gyro[{i}]" for i in (1, 2, 3)]
                       + [f"mag[{i}]" for i in (1, 2, 3)] + ["magWeight", "baroHeight", "baroWeight"])
        input_refs = [vr[n] for n in input_names]
        output_refs = [vr[n] for n in OUTPUTS]
        worst, t = 0.0, 0.0
        for row, expected in zip(reference["inputs"], reference["outputs"]):
            values = row["accel"] + row["gyro"] + row["mag"] + [row["magWeight"], row["baroHeight"], row["baroWeight"]]
            fmu.setReal(input_refs, values)
            fmu.doStep(currentCommunicationPoint=t, communicationStepSize=0.01)
            t = round(t + 0.01, 10)
            got = fmu.getReal(output_refs)
            worst = max(worst, max(abs(a - b) for a, b in zip(got, expected)))
        fmu.terminate()
        fmu.freeInstance()
        check(worst < 1e-9, f"matches the WebAssembly filter over {len(reference['outputs'])} steps "
                            f"(largest difference {worst:.1e})")
    finally:
        shutil.rmtree(unzipdir, ignore_errors=True)

    # 3. FMPy's own simulation loop: a phone held at 30° roll settles there.
    g = 9.81
    signals = np.array([(0.0, 0.0, g * math.sin(math.pi / 6), g * math.cos(math.pi / 6)),
                        (10.0, 0.0, g * math.sin(math.pi / 6), g * math.cos(math.pi / 6))],
                       dtype=[("time", np.float64), ("accel[1]", np.float64), ("accel[2]", np.float64),
                              ("accel[3]", np.float64)])
    result = simulate_fmu(FMU, stop_time=10.0, output_interval=0.01, input=signals,
                          output=["quaternion[1]", "quaternion[2]", "quaternion[3]", "quaternion[4]", "tiltStd"])
    last = result[-1]
    roll = roll_deg(last["quaternion[1]"], last["quaternion[2]"], last["quaternion[3]"], last["quaternion[4]"])
    check(abs(roll - 30.0) < 0.5, f"simulate_fmu: a 30° roll is estimated as {roll:.2f}° after 10 s")

    # 4. Parameters reach the model.
    seeded = simulate_fmu(FMU, stop_time=1.0, output_interval=0.01, input=signals,
                          start_values={"initialRoll": math.pi / 6}, output=["quaternion[1]", "quaternion[2]"])
    q = seeded[0]
    check(abs(roll_deg(q["quaternion[1]"], q["quaternion[2]"], 0, 0) - 30.0) < 1e-6,
          "initialRoll parameter sets the starting tilt")
    return 1 if check.failed else 0


if __name__ == "__main__":
    sys.exit(main())
