"""Encoder mount + magnet holder for the iPower GM3506 (needs: pip install build123d).

z = 0 is the motor's stationary face, +z points away from the motor.
The encoder board's component side faces the motor. Run: python encoder_mount.py
"""
from pathlib import Path
from build123d import *

# Motor (stationary side)
MOTOR_OD, MOTOR_HOLE = 40.0, 12.02      # 4x M2.5 at (+-12.02, +-12.02) = 34 mm circle
HUB_CLEAR_R, HUB_CLEAR_Z = 10.6, 0.8    # spinning hub is 19.5 mm dia, level with the face or below
BORE = 8.6
# Encoder board
PCB_HOLE = 6.7                          # 4x M2 at (+-6.7, +-6.7)
# Mount
PCB_Z = 5.2                             # board surface height: sets the magnet gap
RING_ID, ARM_W = 27.0, 4.8
M25_CLEAR, M2_TAP = 2.7, 1.7
CABLE_W = 10.0                          # open slot for the encoder cable (-y side)
WIRE_W, WIRE_H = 14.0, 2.2              # motor-wire notches on the other three sides
# Magnet holder (6 x 5 mm diametric magnet)
MAG_D, MAG_H = 6.15, 5.05
FLANGE_D, FLANGE_T, BODY_D, FLOOR = 11.2, 1.2, 8.45, 1.0


def cyl(d, z0, z1, x=0.0, y=0.0):
    return Pos(x, y, z0) * Cylinder(d / 2, z1 - z0, align=(Align.CENTER, Align.CENTER, Align.MIN))


def box(x0, x1, y0, y1, z0, z1):
    return Pos(x0, y0, z0) * Box(x1 - x0, y1 - y0, z1 - z0, align=(Align.MIN,) * 3)


def make_mount():
    p = cyl(MOTOR_OD, 0, PCB_Z) - cyl(RING_ID, -1, PCB_Z + 1)
    r0, r1 = PCB_HOLE * 2**0.5, MOTOR_HOLE * 2**0.5
    for a in (45, 135, 225, 315):
        p += Rot(0, 0, a) * (box(r0, r1, -ARM_W / 2, ARM_W / 2, 0, PCB_Z) + cyl(ARM_W, 0, PCB_Z, r0))
    p -= cyl(2 * HUB_CLEAR_R, -1, HUB_CLEAR_Z)
    p -= box(-CABLE_W / 2, CABLE_W / 2, -MOTOR_OD, -RING_ID / 2 + 2, -1, PCB_Z + 1)
    for a in (0, 90, 180):
        p -= Rot(0, 0, a) * box(RING_ID / 2 - 2, MOTOR_OD, -WIRE_W / 2, WIRE_W / 2, -1, WIRE_H)
    for sx in (-1, 1):
        for sy in (-1, 1):
            p -= cyl(M25_CLEAR, -1, PCB_Z + 1, sx * MOTOR_HOLE, sy * MOTOR_HOLE)
            p -= cyl(M2_TAP, -1, PCB_Z + 1, sx * PCB_HOLE, sy * PCB_HOLE)
    return p


def make_holder():
    """Flange face at z = 0 (print side, magnet flush here); body goes up into the shaft."""
    p = cyl(FLANGE_D, 0, FLANGE_T) + cyl(BODY_D, 0, MAG_H + FLOOR)
    p -= cyl(MAG_D, -1, MAG_H)
    p -= Cone(MAG_D / 2 + 0.3, MAG_D / 2, 0.3, align=(Align.CENTER, Align.CENTER, Align.MIN))
    top = p.edges().filter_by(GeomType.CIRCLE).sort_by(Axis.Z)[-1]
    return chamfer(top, 0.4)


if __name__ == "__main__":
    out = Path(__file__).parent
    m, h = make_mount(), make_holder()
    printed = Pos(0, 0, PCB_Z) * Rot(180, 0, 0) * m   # board side down: no supports
    for name, part, stl in (("encoder_mount", m, printed), ("magnet_holder", h, h)):
        print(name, "valid", part.is_valid, "solids", len(part.solids()), "mm3", round(part.volume))
        export_step(part, str(out / f"{name}.step"))
        export_stl(stl, str(out / f"{name}.stl"), tolerance=0.02, angular_tolerance=0.1)
