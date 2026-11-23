"""MentorPi over-lidar 2-DOF gimbal bridge (dual-camera coexistence bracket).

Allows the stock MentorPi 2-DOF PWM gimbal + USB monocular camera to coexist
simultaneously with the direct-mounted, AprilTag-calibrated Orbbec Gemini 2
depth camera and the MS200 2D lidar (when SO-101 arm is NOT installed).

Why over-lidar (and NOT stacked directly on top of Gemini 2):
- Gemini 2 sits on the mid-deck (z=25.3 mm) up to z≈55 mm, tilted up 6.9°.
- MS200 lidar sits on the top plate (z=57.5 mm) with its 360° scan plane at
  z=92.5 mm (top cap ≈92.5 mm). Only ~37 mm exists between Gemini 2 top and
  the laser plane, whereas the stock 2-DOF gimbal is ~50–55 mm tall.
  Placing the gimbal in front of the lidar would slice right across the forward
  lidar sector, blinding obstacle_guard and SLAM.
- Anchoring to the four existing rear M4 through-holes (x=-61 mm,
  y=-24/-8/+8/+24 mm, confirmed unthreaded in layout v3) and rising behind the
  lidar rear bound (x=-39.0 mm) places the gimbal deck at z=108..113 mm:
  - 15.5 mm vertical clearance above the lidar top (z=92.5 mm)
  - 0° forward lidar occlusion (only two narrow rear posts at x=-61 mm)
  - Gemini 2 stays completely untouched (no re-calibration required!)
  - Higher lens vantage (~205 mm above ground) improves close-range person
    framing (sees torso instead of ankles) and gives unobstructed ±90° pan.

CAD brief:
- Units: mm; chassis base_link frame (+X forward, +Y left, +Z up).
- Local origin: base foot bottom center = chassis (-61.0, 0.0, 57.5).
  So chassis_x = local_x - 61.0, chassis_z = local_z + 57.5.
- Print orientation: lay on one side (Y-axis vertical) OR upright with tree
  supports under the deck; PETG / PLA+, 4 walls, 30–40% gyroid.
- CALIPER AUDIT BEFORE PRINTING: verify GIMBAL_BASE_HOLES against the bottom
  bracket of your stock MentorPi 2-DOF yaw servo mount. Elongated M3 slots are
  provided alongside standard holes to absorb ±3 mm pitch variation.
"""

from build123d import Align, Box, Cylinder, Location

# Chassis coordinate reference (mm in base_link)
CHASSIS_TOP_Z = 57.5
LIDAR_TOP_Z = 92.5
ANCHOR_X = -61.0

# Rear base foot (bolts to the verified 4 rear M4 through-holes)
FOOT_X = 22.0
FOOT_Y = 64.0
FOOT_Z = 6.0
M4_CLEARANCE = 4.5
M4_CBORE_D = 8.5
M4_CBORE_DEPTH = 3.0
# Hole Y positions match mechanical/printable/so101_deck_plate.py
CHASSIS_HOLES_Y = (-24.0, -8.0, 8.0, 24.0)

# Twin rear uprights behind lidar (lidar rear bound x=-39.045 -> 16 mm gap)
UPRIGHT_X = 12.0
UPRIGHT_Y = 8.0
UPRIGHT_OFFSET_Y = 22.0        # centerlines at y=±22 mm (leaves 36 mm center cable window)
DECK_BOTTOM_Z = 108.0          # 15.5 mm above lidar top (z=92.5 mm)
DECK_THICKNESS = 5.0           # deck top at z=113.0 mm
UPRIGHT_H = DECK_BOTTOM_Z - (CHASSIS_TOP_Z + FOOT_Z)  # 44.5 mm

# Side stiffening gussets along uprights (rear side only, never encroaching lidar)
GUSSET_X = 6.0
GUSSET_Y = 8.0
GUSSET_H = 14.0

# Top cantilever gimbal platform: spans chassis x=-67..+23 mm, y=±28 mm
# Gimbal yaw axis sits at chassis x=0.0 mm (local x=+61.0 mm), right over lidar center.
DECK_X_MIN_CHASSIS = -67.0
DECK_X_MAX_CHASSIS = 23.0
DECK_Y = 56.0
GIMBAL_CENTER_X_CHASSIS = 0.0

# Stock 2-DOF PWM gimbal base mounting pattern (PROVISIONAL — caliper-check!)
# Includes 4x M3 slots (X-elongated) + central wire pass-through hole.
M3_SLOT_W = 3.4
M3_SLOT_LEN = 9.0
GIMBAL_MOUNT_DX = 14.0         # nominal 28 mm X spacing (slots cover 22..34 mm)
GIMBAL_MOUNT_DY = 14.0         # nominal 28 mm Y spacing
# Secondary wider M3 slot pair for wider metal servo horn/bracket bases (~36 mm Y)
GIMBAL_WIDE_DY = 18.0
CABLE_SLOT_X = 12.0
CABLE_SLOT_Y = 16.0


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
    foot = Box(FOOT_X, FOOT_Y, FOOT_Z, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # Twin rear uprights
    part = foot
    for sign in (-1.0, 1.0):
        upright = Box(
            UPRIGHT_X, UPRIGHT_Y, UPRIGHT_H,
            align=(Align.CENTER, Align.CENTER, Align.MIN),
        ).moved(Location((0.0, sign * UPRIGHT_OFFSET_Y, FOOT_Z)))
        part += upright

    # Cross tie bar high above lidar scan plane (just under deck) for lateral rigidity
    tie_bar = Box(
        UPRIGHT_X, 2 * UPRIGHT_OFFSET_Y - UPRIGHT_Y, 8.0,
        align=(Align.CENTER, Align.CENTER, Align.MAX),
    ).moved(Location((0.0, 0.0, FOOT_Z + UPRIGHT_H)))
    part += tie_bar

    # Top deck cantilevered forward over lidar
    deck_len_x = DECK_X_MAX_CHASSIS - DECK_X_MIN_CHASSIS
    deck_cx_local = (DECK_X_MIN_CHASSIS + DECK_X_MAX_CHASSIS) / 2.0 - ANCHOR_X
    deck_z_local = DECK_BOTTOM_Z - CHASSIS_TOP_Z
    deck = Box(
        deck_len_x, DECK_Y, DECK_THICKNESS,
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    ).moved(Location((deck_cx_local, 0.0, deck_z_local)))
    part += deck

    # Twin underside cantilever ribs along the deck edges (bottom z=103 mm, still >10 mm above lidar!)
    rib_h = 5.0
    rib_w = 4.5
    rib_len = deck_len_x - 4.0
    for sign in (-1.0, 1.0):
        rib = Box(
            rib_len, rib_w, rib_h,
            align=(Align.CENTER, Align.CENTER, Align.MAX),
        ).moved(Location((deck_cx_local, sign * (DECK_Y / 2.0 - rib_w / 2.0), deck_z_local)))
        part += rib

    # Chassis anchor M4 through-holes + counterbores
    for y in CHASSIS_HOLES_Y:
        hole = Cylinder(M4_CLEARANCE / 2.0, FOOT_Z + 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
        part -= hole.moved(Location((0.0, y, -1.0)))
        # Only counterbore inner two holes if outer ones lie under uprights
        if abs(y) < UPRIGHT_OFFSET_Y - UPRIGHT_Y / 2.0 - 2.0:
            cb = Cylinder(M4_CBORE_D / 2.0, M4_CBORE_DEPTH, align=(Align.CENTER, Align.CENTER, Align.MIN))
            part -= cb.moved(Location((0.0, y, FOOT_Z - M4_CBORE_DEPTH + 0.2)))

    # Gimbal base M3 mounting slots (centered at chassis x=0.0 -> local x=+61.0)
    gimbal_x_local = GIMBAL_CENTER_X_CHASSIS - ANCHOR_X
    for dx in (-GIMBAL_MOUNT_DX, GIMBAL_MOUNT_DX):
        for dy in (-GIMBAL_MOUNT_DY, GIMBAL_MOUNT_DY, -GIMBAL_WIDE_DY, GIMBAL_WIDE_DY):
            part -= slot_x(M3_SLOT_LEN, M3_SLOT_W, DECK_THICKNESS + rib_h + 4.0).moved(
                Location((gimbal_x_local + dx, dy, deck_z_local - rib_h - 2.0))
            )

    # Rear cable pass-through notch on deck for USB mono cable + 2x servo leads
    part -= Box(
        CABLE_SLOT_X, CABLE_SLOT_Y, DECK_THICKNESS + 4.0,
        align=(Align.CENTER, Align.CENTER, Align.MIN),
    ).moved(Location((gimbal_x_local - 36.0, 0.0, deck_z_local - 2.0)))

    part.label = "mentorpi_gimbal_over_lidar_bridge_v1"
    return part


if __name__ == "__main__":
    from pathlib import Path
    from build123d import export_step, export_stl

    out_dir = Path(__file__).resolve().parent
    solid = gen_step()
    export_step(solid, str(out_dir / "gimbal_over_lidar_bridge.step"))
    (out_dir / "stl").mkdir(exist_ok=True)
    export_stl(solid, str(out_dir / "stl" / "gimbal_over_lidar_bridge.stl"))
    print("Exported gimbal_over_lidar_bridge STEP & STL")
