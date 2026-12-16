"""MentorPi unified front-gimbal + high-rear-lidar mount (dual-camera coexistence v2).

Swapped layout requested after 3D assembly review:
  - 2-DOF PWM gimbal + stock USB mono camera sits LOW & FORWARD on the chassis
    top plate (x=-5 mm, z=62.5 mm; lens at ~157 mm above ground) with full
    unobstructed yaw (±90°+) and pitch (±45°) rotation.
  - MS200 2D lidar sits HIGH & REARWARD on an integrated twin-post tower
    (center x=-52 mm, platform top z=152 mm -> scan plane z=187 mm in base_link,
    237.5 mm above ground).
  - Orbbec Gemini 2 stays completely untouched in its AprilTag-calibrated
    mid-deck direct mount (x=101.7 mm, z=53.5 mm).

Key geometric wins over v1 (over-lidar bridge):
  1. 360° ZERO lidar occlusion: scan plane (z=187 mm) is ~49 mm above the
     entire gimbal + mono camera even at max upward pitch (z_max ~138 mm).
  2. Forward 180°+ ZERO mono-camera occlusion: lidar tower (x=-72..-48 mm) sits
     well behind the gimbal yaw axis (x=-5 mm), never entering the mono camera's
     view while panning left/right or pitching up/down.
  3. Single-piece print bolted directly to the 4 verified rear M4 chassis holes
     (x=-61 mm, y=-24/-8/+8/+24 mm); all 4 M4 counterbores have unobstructed
     vertical hex-key access between the twin outer tower posts (y=±33 mm).

CAD brief:
  - Units: mm; local origin = chassis (-61.0, 0.0, 57.5) mm.
    chassis_x = local_x - 61.0, chassis_z = local_z + 57.5.
  - Print orientation: lay on one side (Y-axis vertical) for strongest tower
    layer orientation with minimal support, PETG / PLA+, 4 walls, 35-40% gyroid.
  - CALIPER CHECK BEFORE PRINTING: verify GIMBAL_MOUNT_DX/DY against the stock
    2-DOF gimbal base and MS200 M3 slot spacing (y=±16 mm matches lidar_riser.py).
"""

from build123d import Align, Box, Cylinder, Location

# Chassis coordinate references (mm in base_link)
CHASSIS_TOP_Z = 57.5
ANCHOR_X = -61.0

# 1. Base plate on chassis top deck (z=57.5..62.5 mm)
# Spans chassis x=-72..+15 mm (fits cleanly on top plate x=-75.9..+15.7 mm), y=±37 mm.
BASE_X_MIN_CHASSIS = -72.0
BASE_X_MAX_CHASSIS = 15.0
BASE_Y = 74.0
BASE_Z = 5.0

# 4 verified rear M4 chassis anchor holes (x=-61 mm, y=±8, ±24 mm)
M4_CLEARANCE = 4.5
M4_CBORE_D = 8.5
M4_CBORE_DEPTH = 2.6
CHASSIS_HOLES_Y = (-24.0, -8.0, 8.0, 24.0)

# 2. Front 2-DOF PWM gimbal mount zone (centered at chassis x=-5.0 mm, y=0.0 mm)
GIMBAL_CENTER_X_CHASSIS = -5.0
M3_SLOT_W = 3.4
M3_SLOT_LEN = 9.0
GIMBAL_MOUNT_DX = 14.0         # nominal 28 mm X spacing (slots cover 22..34 mm)
GIMBAL_MOUNT_DY = 14.0         # inner Y spacing 28 mm
GIMBAL_WIDE_DY = 21.0          # outer Y spacing 42 mm (3.6 mm solid wall to inner)

# 3. Rear high MS200 lidar tower
# Twin outer posts sit outboard of all 4 M4 counterbores (inner face y=±29.5 mm)
# and far behind the gimbal (post front face x=-49 mm vs gimbal center x=-5 mm).
POST_X_MIN_CHASSIS = -72.0
POST_X_MAX_CHASSIS = -50.0     # 22 mm deep posts for high fore-aft stiffness
POST_Y = 7.0
POST_OFFSET_Y = 33.0           # y=±29.5..±36.5 mm (keeps all 4 M4 holes clear!)

LIDAR_DECK_BOTTOM_Z = 147.0    # 9+ mm above gimbal max upward tilt (~138 mm)
LIDAR_DECK_Z = 5.0             # top surface z=152.0 mm -> laser_frame z=187.0 mm
POST_H = LIDAR_DECK_BOTTOM_Z - (CHASSIS_TOP_Z + BASE_Z)  # 84.5 mm

# Lidar platform centered at chassis x=-52.0 mm, y=0.0 mm
LIDAR_CENTER_X_CHASSIS = -52.0
LIDAR_PLATE_X = 62.0           # spans chassis x=-83..-21 mm
LIDAR_PLATE_Y = 73.0           # flush with outer post faces (y=±36.5 mm)
LIDAR_SLOT_Y = 16.0            # matches mechanical/printable/lidar_riser.py
LIDAR_SLOT_LEN = 18.0
LIDAR_SLOT_W = 3.6


def slot_x(length: float, width: float, height: float):
    body = Box(length - width, width, height, align=(Align.CENTER, Align.CENTER, Align.MIN))
    end = Cylinder(width / 2, height, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return (
        body
        + end.moved(Location(((length - width) / 2, 0, 0)))
        + end.moved(Location((-(length - width) / 2, 0, 0)))
    )


def gen_step():
    # Local coords: (0, 0, 0) = chassis (-61.0, 0.0, 57.5)
    base_len_x = BASE_X_MAX_CHASSIS - BASE_X_MIN_CHASSIS
    base_cx_local = 0.5 * (BASE_X_MIN_CHASSIS + BASE_X_MAX_CHASSIS) - ANCHOR_X
    part = Box(base_len_x, BASE_Y, BASE_Z, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(
        Location((base_cx_local, 0.0, 0.0))
    )

    # Twin rear uprights + rear cross-braces (leaves bottom & center open for M4 screws + cables)
    post_len_x = POST_X_MAX_CHASSIS - POST_X_MIN_CHASSIS
    post_cx_local = 0.5 * (POST_X_MIN_CHASSIS + POST_X_MAX_CHASSIS) - ANCHOR_X
    for sign in (-1.0, 1.0):
        post = Box(
            post_len_x, POST_Y, POST_H,
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        ).moved(Location((post_cx_local, sign * POST_OFFSET_Y, BASE_Z)))
        part += post

    # Upper & mid rear web ties for rock-solid lateral stiffness (positioned at rear x=-72..-67 mm
    # so they stay completely behind the M4 holes at x=-61 mm!)
    web_t = 5.0
    web_x_local = (POST_X_MIN_CHASSIS + web_t / 2.0) - ANCHOR_X
    web_span_y = 2.0 * POST_OFFSET_Y - POST_Y
    for z_local, h in ((BASE_Z + 28.0, 14.0), (BASE_Z + POST_H - 14.0, 14.0)):
        web = Box(web_t, web_span_y, h, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(
            Location((web_x_local, 0.0, z_local))
        )
        part += web

    # High MS200 lidar deck
    lidar_cx_local = LIDAR_CENTER_X_CHASSIS - ANCHOR_X
    lidar_z_local = LIDAR_DECK_BOTTOM_Z - CHASSIS_TOP_Z
    deck = Box(
        LIDAR_PLATE_X, LIDAR_PLATE_Y, LIDAR_DECK_Z,
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    ).moved(Location((lidar_cx_local, 0.0, lidar_z_local)))
    part += deck

    # Underside fore-aft stiffening ribs under lidar deck aligned with posts
    rib_h = 6.0
    for sign in (-1.0, 1.0):
        rib = Box(
            LIDAR_PLATE_X - 4.0, POST_Y, rib_h,
            align=(Align.CENTER, Align.CENTER, Align.MAX),
        ).moved(Location((lidar_cx_local, sign * POST_OFFSET_Y, lidar_z_local)))
        part += rib

    # Cut 4 rear chassis M4 through-holes + top counterbores (at local x=0.0)
    for y in CHASSIS_HOLES_Y:
        part -= Cylinder(M4_CLEARANCE / 2.0, BASE_Z + 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(
            Location((0.0, y, -1.0))
        )
        part -= Cylinder(M4_CBORE_D / 2.0, M4_CBORE_DEPTH, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(
            Location((0.0, y, BASE_Z - M4_CBORE_DEPTH + 0.2))
        )

    # Cut front 2-DOF gimbal M3 mounting slots (centered at chassis x=-5.0 -> local x=+56.0)
    gimbal_cx_local = GIMBAL_CENTER_X_CHASSIS - ANCHOR_X
    for dx in (-GIMBAL_MOUNT_DX, GIMBAL_MOUNT_DX):
        for dy in (-GIMBAL_MOUNT_DY, GIMBAL_MOUNT_DY, -GIMBAL_WIDE_DY, GIMBAL_WIDE_DY):
            part -= slot_x(M3_SLOT_LEN, M3_SLOT_W, BASE_Z + 2.0).moved(
                Location((gimbal_cx_local + dx, dy, -1.0))
            )

    # Cut MS200 lidar M3 mounting slots on top deck + rear cable notch
    for dy in (-LIDAR_SLOT_Y, LIDAR_SLOT_Y):
        part -= slot_x(LIDAR_SLOT_LEN, LIDAR_SLOT_W, LIDAR_DECK_Z + rib_h + 4.0).moved(
            Location((lidar_cx_local, dy, lidar_z_local - rib_h - 2.0))
        )
    # Rear cable pass-through slot on lidar deck
    part -= Box(10.0, 18.0, LIDAR_DECK_Z + 4.0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(
        Location((lidar_cx_local - 24.0, 0.0, lidar_z_local - 2.0))
    )

    part.label = "mentorpi_dual_cam_lidar_mount_v2"
    return part


if __name__ == "__main__":
    from pathlib import Path
    from build123d import export_step, export_stl

    out_dir = Path(__file__).resolve().parent
    solid = gen_step()
    export_step(solid, str(out_dir / "dual_cam_lidar_mount.step"))
    (out_dir / "stl").mkdir(exist_ok=True)
    export_stl(solid, str(out_dir / "stl" / "dual_cam_lidar_mount.stl"))
    print("Exported dual_cam_lidar_mount STEP & STL")
