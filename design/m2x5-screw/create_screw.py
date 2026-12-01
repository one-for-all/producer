"""Generic M2x5 self-tapping screw; millimetres. Run with FreeCAD's Python.
Illustrative geometry, not a manufacturer or standards-certified fastener.
"""
import sys
from pathlib import Path
sys.path.append('/Applications/FreeCAD.app/Contents/Resources/lib')
import FreeCAD as App
import Part

OUT = Path(__file__).resolve().parent
V = App.Vector
# Under-head length 5, major diameter 2, root diameter 1.24, pitch 0.8.
# Tip at z=0, underside of head at z=5.
pitch = 0.8
root = 0.65
helix = Part.makeHelix(pitch, 6.6, root)
helix.translate(V(0,0,-0.8))
# Helical cutting tool with narrow root land and approximately 0.06 mm crest land.
profile = Part.makePolygon([V(1.15,0,-0.54), V(0.62,0,-0.025), V(0.62,0,0.025),
                            V(1.15,0,0.54), V(1.15,0,-0.54)])
profile.translate(V(0,0,-0.8))
thread = Part.Wire(helix.Edges).makePipeShell([Part.Wire(profile.Edges)], True, True)
core = Part.makeCylinder(1.0, 5.0)
blank = core.cut(thread)
# Taper the first 1.3 mm to a point; trim the thread at the bearing face.
envelope = Part.makeCone(0, 1.0, 1.3).fuse(Part.makeCylinder(1.0, 3.7, V(0,0,1.3)))
shank = blank.common(envelope).removeSplitter()
# Continue a helical groove down the point with a conical sweep.
import math
angle = math.degrees(math.atan(0.59/1.3))
path_tip = Part.makeHelix(pitch/math.cos(math.radians(angle)),
                          1.3/math.cos(math.radians(angle)), 0.03, angle)
tip_profile = Part.makePolygon([V(0.55,0,-0.42),V(0.03,0,-0.018),
                                V(0.03,0,0.018),V(0.55,0,0.42),V(0.55,0,-0.42)])
tip_groove = Part.Wire(path_tip.Edges).makePipeShell([tip_profile],True,True)
shank = shank.cut(tip_groove).fuse(Part.makeCone(0, 0.22, 0.40)).removeSplitter()
# Pan head, 4 mm diameter, 1.5 mm high, rounded upper rim.
head = Part.makeCylinder(2.0, 1.5, V(0,0,5))
upper_edges = [e for e in head.Edges if e.BoundBox.ZMin > 6.49]
head = head.makeFillet(0.45, upper_edges)
# Generic straight-sided cross drive: 2.4 mm span, 0.48 mm slot width,
# 0.80 mm recess depth. Not a certified Phillips driver profile.
a = Part.makeBox(2.4, 0.48, 1.0, V(-1.2,-0.24,5.7))
b = Part.makeBox(0.48, 2.4, 1.0, V(-0.24,-1.2,5.7))
shape = shank.fuse(head).cut(a.fuse(b)).removeSplitter()
assert shape.isValid(), 'Invalid final B-rep'
assert len(shape.Solids) == 1, 'Expected one solid'
print('Vertex z range:', min(v.Point.z for v in shape.Vertexes), max(v.Point.z for v in shape.Vertexes))
print('Bounding box:', shape.BoundBox)
path = OUT / 'M2x5_self_tapping_screw.step'
shape.exportStep(str(path))
# Reimport to verify exchange geometry.
check = Part.Shape()
check.read(str(path))
assert check.isValid() and len(check.Solids) == 1
print('STEP volume:', check.Volume, 'source volume:', shape.Volume)
assert abs(check.Volume - shape.Volume) / shape.Volume < 0.005
print(f'Created {path}\nValid solid; volume={shape.Volume:.5f} mm^3; size=4 x 4 x 6.5 mm')

