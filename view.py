#!/usr/bin/env python3
"""
Bruncsoft-H1 (Hybrid 1) — interactive MuJoCo viewer / scripted demo.

    python view.py               # scripted demo (drive, deploy legs, wave hand)
    python view.py --scene       # include the staircase scene
    python view.py --static      # just open the viewer, no scripted motion

Controls in the viewer: drag to orbit, scroll to zoom, double-click to select,
press Tab for the control panel. Cameras (eye_left/right, cam_fl/fr/bl/br) are
selectable from the camera dropdown.

© Viktor Brunclík — CC BY-NC-ND 4.0. Attribution required; non-commercial use
only; no derivatives.
"""
import argparse
import time
from pathlib import Path

import mujoco
import mujoco.viewer

HERE = Path(__file__).parent


def ctrl(model, data, name, value):
    """Set an actuator's control by name (no-op if it doesn't exist)."""
    aid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
    if aid >= 0:
        data.ctrl[aid] = value


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", action="store_true", help="include the staircase scene")
    ap.add_argument("--static", action="store_true", help="no scripted motion")
    args = ap.parse_args()

    xml = HERE / "model" / ("scene.xml" if args.scene else "bruncsoft_h1.xml")
    model = mujoco.MjModel.from_xml_path(str(xml))
    data = mujoco.MjData(model)

    legs = [f"a_leg_{s}_ext" for s in ("fl", "fr", "bl", "br")]
    wheels = [f"drive_{s}" for s in ("fl", "fr", "bl", "br")]
    fingers = ["a_index_mcp", "a_middle_mcp", "a_ring_mcp", "a_little_mcp",
               "a_index_pip", "a_middle_pip", "a_ring_pip", "a_little_pip",
               "a_thumb_cmc_flex", "a_thumb_mcp_flex", "a_thumb_ip"]

    with mujoco.viewer.launch_passive(model, data) as v:
        t0 = time.time()
        while v.is_running():
            t = time.time() - t0

            if not args.static:
                phase = t % 24.0
                if phase < 6:          # roll forward on the wheels
                    for w in wheels:
                        ctrl(model, data, w, 0.6)
                    for lg in legs:
                        ctrl(model, data, lg, 0.0)
                elif phase < 12:       # stop, deploy legs for stairs (rise to 1.6 m)
                    for w in wheels:
                        ctrl(model, data, w, 0.0)
                    for lg in legs:
                        ctrl(model, data, lg, 0.48)
                elif phase < 18:       # wave / grasp with the 27-DOF right hand
                    grip = 0.6 + 0.5 * (1 + __import__("math").sin(t * 2))
                    for f in fingers:
                        ctrl(model, data, f, grip)
                    ctrl(model, data, "a_r_shoulder_pitch", -0.8)
                    ctrl(model, data, "a_r_elbow", 1.0)
                else:                  # relax: open hand, retract legs
                    for f in fingers:
                        ctrl(model, data, f, 0.0)
                    for lg in legs:
                        ctrl(model, data, lg, 0.0)
                    ctrl(model, data, "a_r_shoulder_pitch", 0.0)
                    ctrl(model, data, "a_r_elbow", 0.0)

            mujoco.mj_step(model, data)
            v.sync()
            time.sleep(max(0, model.opt.timestep - (time.time() - t0 - t)))


if __name__ == "__main__":
    main()
