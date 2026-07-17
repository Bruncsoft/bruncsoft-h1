#!/usr/bin/env python3
"""
Bruncsoft-H1 (Hybrid 1) — parametric MuJoCo (MJCF) model builder.

Author:  Viktor Brunclík
License: CC BY-NC-ND 4.0 (attribution, non-commercial, no derivatives) — see ../LICENSE

The robot ("Hybrid 1") is a wheeled/legged humanoid:

  * Rounded, friendly head (1X-style) carrying two eye-level cameras.
  * Torso on a wheeled platform ("plošina") that drives on four wheels.
  * Retractable legs deploy DOWN from the platform to climb stairs, raising the
    robot from 1.20 m (wheels only) to 1.60 m (legs extended).
  * Right hand: 27 DOF, laid out like a human hand (see HAND_DOF below).
  * Left forearm: a black plastic carrying tray behind the elbow
    (20 x 15 cm, 5 cm walls).
  * Six cameras: 2 on the head, 2 forward on the front legs, 2 rearward on the
    back legs — plus IMU / touch / joint sensors throughout.
  * Apple-Watch-style magnetic charging puck docked on a leg.

Run:  python build_model.py   ->  writes bruncsoft_h1.xml next to this file.

The generated XML is committed too, so the sim runs without Python:
    python -m mujoco.viewer --mjcf model/scene.xml
"""

from pathlib import Path

# ----------------------------------------------------------------------------
# The 27 degrees of freedom of the right hand, matching a human hand.
# (wrist 3 + thumb 5 + index 4 + middle 4 + ulnar-palm arch/CMC 3 + ring 4 + little 4)
# ----------------------------------------------------------------------------
HAND_DOF = 27

MM = 0.001  # convenience


def E(tag, attrs=None, children=None, self_close=None):
    """Tiny XML element serialiser -> list of indented lines (indent added later)."""
    attrs = attrs or {}
    a = "".join(f' {k}="{v}"' for k, v in attrs.items())
    if children:
        return [f"<{tag}{a}>", *children, f"</{tag}>"]
    return [f"<{tag}{a}/>"]


def indent(lines, base=0):
    out, depth = [], base
    for ln in lines:
        if ln.startswith("</"):
            depth -= 1
        out.append("  " * depth + ln)
        if ln.startswith("<") and not ln.startswith("</") and not ln.endswith("/>") \
                and not ln.startswith("<!--"):
            depth += 1
    return out


# ----------------------------------------------------------------------------
# Finger builder — 3-phalanx chain (proximal / middle / distal).
# ----------------------------------------------------------------------------
def finger(name, pos, euler, lengths, actuators, sensors, spread=18):
    """A finger with MCP abduction + MCP/PIP/DIP flexion (4 DOF)."""
    lp, lm, ld = lengths  # proximal, middle, distal phalanx lengths
    r = 0.008
    tip_site = f"tip_{name}"

    distal = E("body", {"name": f"{name}_distal", "pos": f"0 0 {lm}"}, [
        *E("joint", {"name": f"{name}_dip", "axis": "0 1 0", "range": "0 80"}),
        *E("geom", {"class": "visual", "type": "capsule",
                    "fromto": f"0 0 0 0 0 {ld}", "size": f"{r*0.85}"}),
        *E("site", {"name": tip_site, "pos": f"0 0 {ld}", "size": "0.007",
                    "group": "4"}),
    ])
    middle = E("body", {"name": f"{name}_middle", "pos": f"0 0 {lp}"}, [
        *E("joint", {"name": f"{name}_pip", "axis": "0 1 0", "range": "0 100"}),
        *E("geom", {"class": "visual", "type": "capsule",
                    "fromto": f"0 0 0 0 0 {lm}", "size": f"{r*0.9}"}),
        *distal,
    ])
    proximal = E("body", {"name": f"{name}_prox", "pos": pos, "euler": euler}, [
        *E("joint", {"name": f"{name}_abd", "axis": "1 0 0", "range": f"-{spread} {spread}"}),
        *E("joint", {"name": f"{name}_mcp", "axis": "0 1 0", "range": "-10 90"}),
        *E("geom", {"class": "visual", "type": "capsule",
                    "fromto": f"0 0 0 0 0 {lp}", "size": f"{r}"}),
        *middle,
    ])
    for j in ("abd", "mcp", "pip", "dip"):
        actuators.append((f"{name}_{j}", 3.0))
    sensors.append(("touch", tip_site, f"touch_{name}"))
    sensors.append(("jointpos", f"{name}_mcp", f"pos_{name}_mcp"))
    return proximal


def thumb(pos, actuators, sensors):
    """Thumb: CMC abd + CMC flex + MCP flex + MCP abd + IP flex (5 DOF)."""
    r = 0.009
    tip = "tip_thumb"
    distal = E("body", {"name": "thumb_distal", "pos": "0 0 0.030"}, [
        *E("joint", {"name": "thumb_ip", "axis": "0 1 0", "range": "0 80"}),
        *E("geom", {"class": "visual", "type": "capsule",
                    "fromto": "0 0 0 0 0 0.028", "size": f"{r*0.8}"}),
        *E("site", {"name": tip, "pos": "0 0 0.028", "size": "0.008", "group": "4"}),
    ])
    proximal = E("body", {"name": "thumb_prox", "pos": "0 0 0.034"}, [
        *E("joint", {"name": "thumb_mcp_flex", "axis": "0 1 0", "range": "0 60"}),
        *E("joint", {"name": "thumb_mcp_abd", "axis": "1 0 0", "range": "-20 20"}),
        *E("geom", {"class": "visual", "type": "capsule",
                    "fromto": "0 0 0 0 0 0.032", "size": f"{r*0.9}"}),
        *distal,
    ])
    meta = E("body", {"name": "thumb_meta", "pos": pos, "euler": "0 45 -30"}, [
        *E("joint", {"name": "thumb_cmc_abd", "axis": "0 0 1", "range": "-45 15"}),
        *E("joint", {"name": "thumb_cmc_flex", "axis": "0 1 0", "range": "-10 55"}),
        *E("geom", {"class": "visual", "type": "capsule",
                    "fromto": "0 0 0 0 0 0.034", "size": f"{r}"}),
        *proximal,
    ])
    for j in ("thumb_cmc_abd", "thumb_cmc_flex", "thumb_mcp_flex",
              "thumb_mcp_abd", "thumb_ip"):
        actuators.append((j, 3.0))
    sensors.append(("touch", tip, "touch_thumb"))
    return meta


def build():
    actuators = []   # (joint_name, gear/kp-ish)
    wheel_motors = []
    sensors = []     # (kind, target, name)

    # ---- Right hand (27 DOF) ------------------------------------------------
    # palm is fixed to the wrist; ulnar half (ring+little) sits on a mobile
    # segment giving the transverse palmar arch + the two ulnar CMC joints.
    index_f = finger("index",  "0.018 0 0.028", "0 0 0", (0.040, 0.026, 0.020), actuators, sensors)
    middle_f = finger("middle", "0.006 0 0.030", "0 0 0", (0.045, 0.030, 0.022), actuators, sensors)

    ring_f = finger("ring",   "0 0 0.014", "0 0 0", (0.042, 0.028, 0.020), actuators, sensors)
    ring_meta = E("body", {"name": "ring_meta", "pos": "-0.006 0 0.016"}, [
        *E("joint", {"name": "ring_cmc", "axis": "0 1 0", "range": "0 15"}),
        *E("geom", {"class": "visual", "type": "capsule",
                    "fromto": "0 0 0 0 0 0.014", "size": "0.008"}),
        *ring_f,
    ])
    little_f = finger("little", "0 0 0.012", "0 0 0", (0.035, 0.022, 0.018), actuators, sensors)
    little_meta = E("body", {"name": "little_meta", "pos": "-0.018 0 0.012"}, [
        *E("joint", {"name": "little_cmc", "axis": "0 1 0", "range": "0 22"}),
        *E("geom", {"class": "visual", "type": "capsule",
                    "fromto": "0 0 0 0 0 0.012", "size": "0.0075"}),
        *little_f,
    ])
    ulnar_palm = E("body", {"name": "palm_ulnar", "pos": "-0.020 0 0.006"}, [
        *E("joint", {"name": "palm_arch", "axis": "0 0 1", "range": "0 25"}),
        *E("geom", {"class": "visual", "type": "box", "size": "0.014 0.010 0.012",
                    "pos": "0 0 0.006"}),
        *ring_meta,
        *little_meta,
    ])
    for j in ("ring_cmc", "little_cmc", "palm_arch"):
        actuators.append((j, 2.0))

    palm = E("body", {"name": "r_palm", "pos": "0 0 0.02"}, [
        *E("geom", {"class": "visual", "type": "box", "size": "0.035 0.014 0.022",
                    "pos": "0 0 0.012", "material": "skin"}),
        *E("site", {"name": "palm_touch", "type": "box", "size": "0.033 0.013 0.02",
                    "pos": "0 0 0.012", "group": "4"}),
        *index_f, *middle_f, *ulnar_palm,
        *thumb("0.030 0 0.004", actuators, sensors),
    ])
    sensors.append(("touch", "palm_touch", "touch_palm"))

    # wrist: pitch / yaw(deviation) / roll (3 DOF)
    r_wrist = E("body", {"name": "r_wrist", "pos": "0 0 -0.24"}, [
        *E("joint", {"name": "wrist_pitch", "axis": "0 1 0", "range": "-70 70"}),
        *E("joint", {"name": "wrist_yaw",   "axis": "1 0 0", "range": "-25 25"}),
        *E("joint", {"name": "wrist_roll",  "axis": "0 0 1", "range": "-90 90"}),
        *E("geom", {"class": "visual", "type": "capsule",
                    "fromto": "0 0 0 0 0 0.02", "size": "0.022", "material": "accent"}),
        *palm,
    ])
    for j in ("wrist_pitch", "wrist_yaw", "wrist_roll"):
        actuators.append((j, 6.0))

    # right arm: shoulder(3) + elbow(1) + forearm carrying the wrist/hand
    r_forearm = E("body", {"name": "r_forearm", "pos": "0 0 -0.26"}, [
        *E("joint", {"name": "r_elbow", "axis": "0 1 0", "range": "0 145"}),
        *E("geom", {"class": "visual", "type": "capsule",
                    "fromto": "0 0 0 0 0 -0.24", "size": "0.03", "material": "shell"}),
        *r_wrist,
    ])
    r_upper = E("body", {"name": "r_upper_arm", "pos": "0 -0.20 0.62"}, [
        *E("joint", {"name": "r_shoulder_pitch", "axis": "0 1 0", "range": "-150 60"}),
        *E("joint", {"name": "r_shoulder_roll",  "axis": "1 0 0", "range": "-90 20"}),
        *E("joint", {"name": "r_shoulder_yaw",   "axis": "0 0 1", "range": "-90 90"}),
        *E("geom", {"class": "visual", "type": "capsule",
                    "fromto": "0 0 0 0 0 -0.26", "size": "0.035", "material": "shell"}),
        *r_forearm,
    ])
    for j in ("r_shoulder_pitch", "r_shoulder_roll", "r_shoulder_yaw", "r_elbow"):
        actuators.append((j, 30.0))

    # ---- Left arm: black carrying tray behind the elbow ---------------------
    # Tray: 0.20 (x, length) x 0.15 (y, width), floor + four 0.05 m walls.
    def tray():
        hx, hy, wall, t = 0.10, 0.075, 0.05, 0.004
        base = E("geom", {"class": "visual", "type": "box",
                          "size": f"{hx} {hy} {t}", "pos": "0 0 0", "material": "tray"})
        walls = []
        walls += E("geom", {"class": "visual", "type": "box",
                            "size": f"{t} {hy} {wall/2}", "pos": f"{hx} 0 {wall/2}",
                            "material": "tray"})
        walls += E("geom", {"class": "visual", "type": "box",
                            "size": f"{t} {hy} {wall/2}", "pos": f"{-hx} 0 {wall/2}",
                            "material": "tray"})
        walls += E("geom", {"class": "visual", "type": "box",
                            "size": f"{hx} {t} {wall/2}", "pos": f"0 {hy} {wall/2}",
                            "material": "tray"})
        walls += E("geom", {"class": "visual", "type": "box",
                            "size": f"{hx} {t} {wall/2}", "pos": f"0 {-hy} {wall/2}",
                            "material": "tray"})
        return E("body", {"name": "l_tray", "pos": "0 0 -0.14", "euler": "0 0 0"}, [
            *base, *walls,
            *E("site", {"name": "tray_touch", "type": "box",
                        "size": f"{hx} {hy} 0.01", "pos": "0 0 0.01", "group": "4"}),
        ])

    l_forearm = E("body", {"name": "l_forearm", "pos": "0 0 -0.26"}, [
        *E("joint", {"name": "l_elbow", "axis": "0 1 0", "range": "0 145"}),
        *E("geom", {"class": "visual", "type": "capsule",
                    "fromto": "0 0 0 0 0 -0.24", "size": "0.03", "material": "shell"}),
        *E("geom", {"class": "visual", "type": "capsule",  # simple left end effector
                    "fromto": "0 0 -0.24 0 0 -0.30", "size": "0.022", "material": "accent"}),
        *tray(),
    ])
    l_upper = E("body", {"name": "l_upper_arm", "pos": "0 0.20 0.62"}, [
        *E("joint", {"name": "l_shoulder_pitch", "axis": "0 1 0", "range": "-150 60"}),
        *E("joint", {"name": "l_shoulder_roll",  "axis": "1 0 0", "range": "-20 90"}),
        *E("joint", {"name": "l_shoulder_yaw",   "axis": "0 0 1", "range": "-90 90"}),
        *E("geom", {"class": "visual", "type": "capsule",
                    "fromto": "0 0 0 0 0 -0.26", "size": "0.035", "material": "shell"}),
        *l_forearm,
    ])
    for j in ("l_shoulder_pitch", "l_shoulder_roll", "l_shoulder_yaw", "l_elbow"):
        actuators.append((j, 30.0))

    # ---- Head: rounded 1X-style, two eye-level cameras ----------------------
    head = E("body", {"name": "head", "pos": "0 0 0.74"}, [
        *E("joint", {"name": "neck_yaw",   "axis": "0 0 1", "range": "-80 80"}),
        *E("joint", {"name": "neck_pitch", "axis": "0 1 0", "range": "-30 40"}),
        *E("geom", {"class": "visual", "type": "capsule",
                    "fromto": "0 0 -0.14 0 0 0.05", "size": "0.035", "material": "shell"}),
        *E("geom", {"class": "visual", "type": "sphere", "size": "0.095",
                    "pos": "0 0 0.13", "material": "head"}),
        # dark "visor" band at eye level
        *E("geom", {"class": "visual", "type": "box", "size": "0.085 0.06 0.028",
                    "pos": "0.03 0 0.135", "material": "visor"}),
        # two eye-level cameras
        *E("camera", {"name": "eye_left",  "pos": "0.09 0.04 0.135",
                      "euler": "90 0 90", "fovy": "70"}),
        *E("camera", {"name": "eye_right", "pos": "0.09 -0.04 0.135",
                      "euler": "90 0 90", "fovy": "70"}),
        *E("geom", {"class": "visual", "type": "sphere", "size": "0.012",
                    "pos": "0.095 0.04 0.135", "material": "lens"}),
        *E("geom", {"class": "visual", "type": "sphere", "size": "0.012",
                    "pos": "0.095 -0.04 0.135", "material": "lens"}),
        *E("site", {"name": "head_imu", "pos": "0 0 0.13", "size": "0.01", "group": "4"}),
    ])
    for j in ("neck_yaw", "neck_pitch"):
        actuators.append((j, 8.0))

    # ---- Torso (fixed to the wheeled chassis) -------------------------------
    torso = E("body", {"name": "torso", "pos": "0 0 0.20"}, [
        *E("geom", {"class": "visual", "type": "box", "size": "0.13 0.16 0.10",
                    "pos": "0 0 0.06", "material": "shell"}),      # pelvis / hip
        *E("geom", {"class": "visual", "type": "capsule",
                    "fromto": "0 0 0.12 0 0 0.56", "size": "0.11", "material": "shell"}),
        *E("geom", {"class": "visual", "type": "box", "size": "0.16 0.18 0.06",
                    "pos": "0 0 0.60", "material": "accent"}),      # shoulder yoke
        *E("site", {"name": "chest_imu", "pos": "0 0 0.4", "size": "0.01", "group": "4"}),
        *head, *r_upper, *l_upper,
    ])

    # ---- Retractable legs (prismatic, deploy DOWN for stairs) ---------------
    # front legs carry the two forward cameras, back legs the two rear cameras.
    # Telescoping design: a long inner rod (moving) slides inside a fixed outer
    # sleeve on the chassis. The rod is long enough that its top always overlaps
    # the sleeve — no gap when extended — and when retracted the rod's top tucks
    # up inside the torso column, so the robot reads as "wheels only" at 1.20 m.
    def leg(name, cx, cy, cam_dir):
        if cam_dir == "front":
            cam = E("camera", {"name": f"cam_{name}", "pos": "0.045 0 -0.06",
                               "euler": "90 0 90", "fovy": "75"})
            lens_pos = "0.05 0 -0.06"
        else:
            cam = E("camera", {"name": f"cam_{name}", "pos": "-0.045 0 -0.06",
                               "euler": "90 0 -90", "fovy": "75"})
            lens_pos = "-0.05 0 -0.06"
        foot = E("body", {"name": f"foot_{name}", "pos": "0 0 -0.10"}, [
            *E("geom", {"class": "collision", "type": "box",
                        "size": "0.055 0.04 0.02", "material": "rubber"}),
            *E("site", {"name": f"foot_{name}_touch", "type": "box",
                        "size": "0.055 0.04 0.02", "group": "4"}),
        ])
        # fixed outer sleeve on the chassis (dark housing, always visible)
        sleeve = E("geom", {"class": "visual", "type": "cylinder", "size": "0.037 0.15",
                            "pos": f"{cx} {cy} -0.14", "material": "platform"})
        body = E("body", {"name": f"leg_{name}", "pos": f"{cx} {cy} 0"}, [
            *E("joint", {"name": f"leg_{name}_ext", "type": "slide", "axis": "0 0 -1",
                         "range": "0 0.46"}),
            *E("geom", {"class": "visual", "type": "capsule",
                        "fromto": "0 0 0.30 0 0 -0.10", "size": "0.024", "material": "accent"}),
            *cam,
            *E("geom", {"class": "visual", "type": "sphere", "size": "0.011",
                        "pos": lens_pos, "material": "lens"}),
            *foot,
        ])
        body = sleeve + body
        actuators.append((f"leg_{name}_ext", 400.0))  # strong: lifts the robot
        sensors.append(("touch", f"foot_{name}_touch", f"touch_foot_{name}"))
        return body

    legs = []
    legs += leg("fl", 0.10, 0.11, "front")
    legs += leg("fr", 0.10, -0.11, "front")
    legs += leg("bl", -0.10, 0.11, "back")
    legs += leg("br", -0.10, -0.11, "back")

    # ---- Wheels (4, driven) -------------------------------------------------
    def wheel(name, cx, cy):
        actuators_wheel = f"drive_{name}"
        wheel_motors.append(actuators_wheel)
        return E("body", {"name": f"wheel_{name}", "pos": f"{cx} {cy} -0.02"}, [
            *E("joint", {"name": f"wheel_{name}", "axis": "0 1 0"}),
            *E("geom", {"class": "collision", "type": "cylinder", "size": "0.11 0.035",
                        "euler": "90 0 0", "material": "rubber",
                        "friction": "1.4 0.02 0.001"}),
        ])

    wheels = []
    wheels += wheel("fl", 0.20, 0.19)
    wheels += wheel("fr", 0.20, -0.19)
    wheels += wheel("bl", -0.20, 0.19)
    wheels += wheel("br", -0.20, -0.19)

    # ---- Charger: Apple-Watch-style magnetic puck docked on a leg -----------
    # Apple-Watch-style magnetic charging puck, docked on the front-left leg housing.
    charger = E("body", {"name": "charger_dock", "pos": "0.10 0.15 -0.12"}, [
        *E("geom", {"class": "visual", "type": "cylinder", "size": "0.024 0.006",
                    "euler": "90 0 0", "pos": "0 0.01 0", "material": "charger"}),
        *E("geom", {"class": "visual", "type": "cylinder", "size": "0.014 0.007",
                    "euler": "90 0 0", "pos": "0 0.016 0", "material": "lens"}),
        *E("site", {"name": "charge_site", "pos": "0 0.02 0", "size": "0.01",
                    "group": "4"}),
    ])

    # ---- Chassis (the wheeled platform) + freejoint -------------------------
    chassis = E("body", {"name": "chassis", "pos": "0 0 0.13"}, [
        *E("freejoint", {"name": "root"}),
        *E("geom", {"class": "collision", "type": "box", "size": "0.24 0.18 0.06",
                    "material": "platform"}),
        *E("geom", {"class": "visual", "type": "box", "size": "0.25 0.19 0.02",
                    "pos": "0 0 0.06", "material": "shell"}),
        *E("site", {"name": "base_imu", "pos": "0 0 0", "size": "0.01", "group": "4"}),
        *torso, *legs, *wheels, *charger,
    ])

    # ---- Assemble the document ---------------------------------------------
    assets = [
        *E("texture", {"type": "skybox", "builtin": "gradient",
                       "rgb1": "0.55 0.62 0.72", "rgb2": "0.12 0.14 0.18",
                       "width": "512", "height": "512"}),
        *E("texture", {"name": "grid", "type": "2d", "builtin": "checker",
                       "rgb1": "0.22 0.24 0.28", "rgb2": "0.28 0.30 0.35",
                       "width": "512", "height": "512"}),
        *E("material", {"name": "grid", "texture": "grid", "texrepeat": "12 12",
                        "reflectance": "0.1"}),
        *E("material", {"name": "shell",    "rgba": "0.82 0.84 0.88 1", "reflectance": "0.25"}),
        *E("material", {"name": "head",     "rgba": "0.93 0.94 0.96 1", "reflectance": "0.3"}),
        *E("material", {"name": "visor",    "rgba": "0.08 0.09 0.11 1", "reflectance": "0.4"}),
        *E("material", {"name": "accent",   "rgba": "0.0 0.44 0.89 1",  "reflectance": "0.3"}),
        *E("material", {"name": "skin",     "rgba": "0.86 0.87 0.9 1"}),
        *E("material", {"name": "tray",     "rgba": "0.06 0.06 0.07 1", "reflectance": "0.05"}),
        *E("material", {"name": "rubber",   "rgba": "0.10 0.10 0.12 1"}),
        *E("material", {"name": "platform", "rgba": "0.20 0.21 0.24 1", "reflectance": "0.15"}),
        *E("material", {"name": "lens",     "rgba": "0.15 0.6 0.9 1",   "reflectance": "0.6"}),
        *E("material", {"name": "charger",  "rgba": "0.85 0.85 0.88 1", "reflectance": "0.5"}),
    ]

    defaults = E("default", {}, [
        *E("geom", {"solref": "0.01 1", "solimp": "0.9 0.95 0.001"}),
        *E("joint", {"damping": "0.8", "armature": "0.01"}),
        *E("default", {"class": "visual"},
           E("geom", {"contype": "0", "conaffinity": "0", "group": "2",
                      "material": "shell"})),
        *E("default", {"class": "collision"},
           E("geom", {"contype": "1", "conaffinity": "1", "group": "3"})),
        *E("default", {"class": "act"},
           E("position", {"kp": "40", "ctrlrange": "-3.2 3.2"})),
    ])

    # actuators
    act_lines = []
    for jname, kp in actuators:
        act_lines += E("position", {"name": f"a_{jname}", "joint": jname,
                                    "kp": f"{kp*12:.0f}", "kv": f"{max(kp*0.6,1):.1f}"})
    for m in wheel_motors:
        jn = m.replace("drive_", "wheel_")
        act_lines += E("motor", {"name": m, "joint": jn, "gear": "6",
                                 "ctrlrange": "-1 1"})

    # sensors
    sens_lines = []
    sens_lines += E("accelerometer", {"name": "acc_base", "site": "base_imu"})
    sens_lines += E("gyro", {"name": "gyro_base", "site": "base_imu"})
    sens_lines += E("framequat", {"name": "orient_base", "objtype": "site", "objname": "base_imu"})
    sens_lines += E("accelerometer", {"name": "acc_head", "site": "head_imu"})
    sens_lines += E("gyro", {"name": "gyro_head", "site": "head_imu"})
    for kind, target, name in sensors:
        if kind == "touch":
            sens_lines += E("touch", {"name": name, "site": target})
        elif kind == "jointpos":
            sens_lines += E("jointpos", {"name": name, "joint": target})

    body = [
        *E("light", {"name": "top", "pos": "0 0 3", "dir": "0 0 -1",
                     "directional": "true", "diffuse": "0.7 0.7 0.7"}),
        *E("light", {"name": "side", "pos": "2 -1 2.4", "dir": "-0.6 0.3 -0.7",
                     "diffuse": "0.4 0.4 0.45"}),
        *E("geom", {"name": "floor", "type": "plane", "size": "0 0 0.05",
                    "material": "grid", "contype": "1", "conaffinity": "1"}),
        *chassis,
    ]

    doc = E("mujoco", {"model": "bruncsoft_h1"}, [
        *E("compiler", {"angle": "degree", "autolimits": "true", "meshdir": "assets"}),
        *E("option", {"timestep": "0.002", "integrator": "implicitfast",
                      "gravity": "0 0 -9.81"}),
        *E("visual", {}, [
            *E("headlight", {"diffuse": "0.6 0.6 0.6", "ambient": "0.35 0.35 0.35",
                             "specular": "0.2 0.2 0.2"}),
            *E("rgba", {"haze": "0.15 0.17 0.2 1"}),
            *E("global", {"azimuth": "140", "elevation": "-20",
                          "offwidth": "1280", "offheight": "1280"}),
        ]),
        *E("asset", {}, assets),
        *defaults,
        *E("worldbody", {}, body),
        *E("actuator", {}, act_lines),
        *E("sensor", {}, sens_lines),
    ])

    xml = '<?xml version="1.0" encoding="utf-8"?>\n' + "\n".join(indent(doc))
    out = Path(__file__).with_name("bruncsoft_h1.xml")
    out.write_text(xml + "\n")

    n_act = len(actuators) + len(wheel_motors)
    hand_joints = [a for a, _ in actuators if any(
        a.startswith(p) for p in ("wrist_", "thumb_", "index_", "middle_",
                                  "ring_", "little_", "palm_"))]
    print(f"wrote {out}  ({len(xml.splitlines())} lines)")
    print(f"right-hand DOF: {len(hand_joints)} (target {HAND_DOF})")
    print(f"total actuators: {n_act}")
    assert len(hand_joints) == HAND_DOF, f"hand DOF {len(hand_joints)} != {HAND_DOF}"
    return out


if __name__ == "__main__":
    build()
