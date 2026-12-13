"""Fits XLeRobot's dual-wheel clamp to the walker wheels we bought.

Run with FreeCAD's command-line Python, from the repository root:

  FreeCADCmd fab/xlerobot/wheel_clamp.py
  SLOT_W=5 HUB_D=32 FreeCADCmd fab/xlerobot/wheel_clamp.py

XLeRobot 0.4.0 holds each driven wheel between two printed 60 mm discs. The
wheel's 5 spokes sit in 5 slots, its hub in a centre pocket, and 5 M3 screws
pull the discs together. Measured on upstream's STEP file: slots 4.0 mm wide,
pocket 30.0 mm across, both 10 mm deep on each disc.

This script always writes a fit gauge: a 5.2 mm thin copy of a disc's wheel
face with those openings. Print it first (a few minutes, floor down) and
press it onto the wheel's hub. If the wheel does not go in,
set SLOT_W and HUB_D (in mm) to what it needs: the script then also cuts
upstream's two discs wider and writes them next to the gauge. It only removes
material, so every other upstream feature (servo horn seat, bearing seat, nut
pockets) stays as designed.
"""

import math
import os
import pathlib
import urllib.request

import FreeCAD
import MeshPart
import Part

HERE = pathlib.Path(__file__).resolve().parent
OUT = HERE / "out"
UPSTREAM = HERE / "upstream" / "XLeRobot040_dualwheelbase.step"
UPSTREAM_COMMIT = "7af6d56384391a04f5e9ec4978639eb59c0bf113"
UPSTREAM_URL = (
  "https://raw.githubusercontent.com/Vector-Wangel/XLeRobot/"
  f"{UPSTREAM_COMMIT}/hardware/step/XLeRobot_040/"
  "XLeRobot040_dualwheelbase.step"
)

# Upstream's openings, measured on the STEP file.
UPSTREAM_SLOT_W = 4.0
UPSTREAM_HUB_D = 30.0
DISC_D = 60.0
SPOKES = 5
SCREW_CIRCLE_R = 25.4
SCREW_HOLE_D = 3.4

# The 5 clamp screws sit between the slots. Wider cuts would reach them.
MAX_SLOT_W = 8.0
MAX_HUB_D = 42.0

SLOT_W = float(os.environ.get("SLOT_W", UPSTREAM_SLOT_W))
HUB_D = float(os.environ.get("HUB_D", UPSTREAM_HUB_D))
GAUGE_FLOOR = 1.2
GAUGE_WALL = 4.0

V = FreeCAD.Vector


def fail(message):
  # FreeCADCmd does not show a SystemExit message, so print it.
  FreeCAD.Console.PrintError(f"ERROR: {message}\n")
  raise SystemExit(1)


def fetch_upstream():
  if UPSTREAM.exists():
    return
  UPSTREAM.parent.mkdir(parents=True, exist_ok=True)
  urllib.request.urlretrieve(UPSTREAM_URL, UPSTREAM)


def find_discs(shape):
  """Returns (servo side disc, outer disc) from upstream's assembly."""
  servo = outer = None
  for solid in shape.Solids:
    b = solid.BoundBox
    if abs(b.YLength - DISC_D) > 0.1 or abs(b.ZLength - DISC_D) > 0.1:
      continue
    if abs(b.XLength - 23.46) < 0.1 and servo is None:
      servo = solid
    elif abs(b.XLength - 15.0) < 0.1 and outer is None:
      outer = solid
  if servo is None or outer is None:
    fail("wheel discs not found in the upstream STEP file")
  return servo, outer


def lay_flat(solid, wheel_face_at_xmin):
  """Moves a disc so its axis is Z and its wheel face lies on z = 0."""
  b = solid.BoundBox
  x_face = b.XMin if wheel_face_at_xmin else b.XMax
  centre = V(x_face, (b.YMin + b.YMax) / 2, (b.ZMin + b.ZMax) / 2)
  moved = solid.translated(-centre)
  angle = -90 if wheel_face_at_xmin else 90
  return moved.rotated(V(0, 0, 0), V(0, 1, 0), angle)


def slot_angles(disc):
  """Finds the slot directions in degrees from the disc's own slot walls."""
  angles = set()
  for face in disc.Faces:
    surface = face.Surface
    if type(surface).__name__ != "Plane" or abs(surface.Axis.z) > 0.01:
      continue
    offset = abs(surface.Position.dot(surface.Axis))
    if abs(offset - UPSTREAM_SLOT_W / 2) > 0.01:
      continue
    # A slot wall runs along the slot, so the slot points along the wall,
    # away from the axis.
    c = face.CenterOfMass
    along = V(-surface.Axis.y, surface.Axis.x, 0)
    if along.dot(V(c.x, c.y, 0)) < 0:
      along = V(-along.x, -along.y, 0)
    angles.add(round(math.degrees(math.atan2(along.y, along.x))))
  if len(angles) != SPOKES:
    fail(f"expected {SPOKES} slots, found {sorted(angles)}")
  return sorted(angles)


def openings(angles, slot_w, hub_d, z0, z1):
  """The hub pocket and the slots as one cutting tool between z0 and z1."""
  tool = Part.makeCylinder(hub_d / 2, z1 - z0, V(0, 0, z0))
  for angle in angles:
    slot = Part.makeBox(DISC_D, slot_w, z1 - z0, V(0, -slot_w / 2, z0))
    tool = tool.fuse(slot.rotated(V(0, 0, 0), V(0, 0, 1), angle))
  return tool


def pocket_depth(disc):
  depth = 0.0
  for face in disc.Faces:
    surface = face.Surface
    if type(surface).__name__ == "Cylinder":
      if abs(surface.Radius - UPSTREAM_HUB_D / 2) < 0.01:
        depth = max(depth, face.BoundBox.ZMax)
  return depth


def write_stl(shape, name):
  OUT.mkdir(parents=True, exist_ok=True)
  mesh = MeshPart.meshFromShape(
    Shape=shape, LinearDeflection=0.03, AngularDeflection=0.2
  )
  mesh.write(str(OUT / name))
  b = shape.BoundBox
  print(
    f"{name}: {b.XLength:.1f} x {b.YLength:.1f} x {b.ZLength:.1f} mm,"
    f" {shape.Volume / 1000:.1f} cm3"
  )


def gauge(angles):
  # The floor keeps the five segments together and has a sight hole.
  height = GAUGE_FLOOR + GAUGE_WALL
  body = Part.makeCylinder(DISC_D / 2, height)
  body = body.cut(openings(angles, SLOT_W, HUB_D, GAUGE_FLOOR, height + 1))
  body = body.cut(Part.makeCylinder(5, GAUGE_FLOOR + 2, V(0, 0, -1)))
  for i in range(SPOKES):
    angle = math.radians(angles[i] + 180 / SPOKES)
    hole = Part.makeCylinder(
      SCREW_HOLE_D / 2,
      height + 2,
      V(
        SCREW_CIRCLE_R * math.cos(angle),
        SCREW_CIRCLE_R * math.sin(angle),
        -1,
      ),
    )
    body = body.cut(hole)
  return body


def main():
  if SLOT_W < UPSTREAM_SLOT_W or HUB_D < UPSTREAM_HUB_D:
    fail(
      "SLOT_W and HUB_D can only grow: this script removes material."
      f" Upstream is {UPSTREAM_SLOT_W} and {UPSTREAM_HUB_D} mm."
    )
  if SLOT_W > MAX_SLOT_W or HUB_D > MAX_HUB_D:
    fail(
      f"SLOT_W above {MAX_SLOT_W} or HUB_D above {MAX_HUB_D} mm would cut"
      " into the clamp screw holes. That wheel needs a new clamp design."
    )
  fetch_upstream()
  assembly = Part.Shape()
  assembly.read(str(UPSTREAM))
  servo, outer = find_discs(assembly)
  servo = lay_flat(servo, wheel_face_at_xmin=True)
  outer = lay_flat(outer, wheel_face_at_xmin=False)
  angles = slot_angles(servo)

  write_stl(gauge(angles), "wheel_fit_gauge.stl")

  if SLOT_W == UPSTREAM_SLOT_W and HUB_D == UPSTREAM_HUB_D:
    print("Upstream openings: print upstream's discs if the gauge fits.")
    return
  for disc, name in (
    (servo, "wheel_clamp_servo_side.stl"),
    (outer, "wheel_clamp_outer.stl"),
  ):
    tool = openings(slot_angles(disc), SLOT_W, HUB_D, -1, pocket_depth(disc))
    cut = disc.cut(tool)
    if len(cut.Solids) != 1:
      fail(f"{name}: the cut split the disc into pieces")
    write_stl(cut, name)


main()
