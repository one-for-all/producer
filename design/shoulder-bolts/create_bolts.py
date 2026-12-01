"""Build the reference-style shoulder bolts, in millimetres.

Run with FreeCAD's bundled Python:
  .../bin/python create_bolts.py --thread-length MM --thread-diameter MM --pitch MM

The shoulder length is measured from the head bearing face to the shoulder end.
Thread extension includes the 0.5 mm relief/runout, as in the supplied reference.
The original SolidWorks file is never modified.
"""
import argparse
import json
import math
import sys
from pathlib import Path

sys.path.append('/Applications/FreeCAD.app/Contents/Resources/lib')
import FreeCAD as App
import Part

V = App.Vector
OUT = Path(__file__).resolve().parent


def checked(shape, label):
    assert not shape.isNull(), label + ': null shape'
    assert shape.isValid(), label + ': invalid B-rep'
    assert shape.isClosed(), label + ': open shape'
    assert len(shape.Solids) == 1, label + ': expected one solid'
    return shape


def make_bolt(shoulder_length, extension, diameter, pitch):
    """Head bearing face z=0; head +Z; shoulder/thread extend toward -Z."""
    major = diameter / 2
    # Nominal ISO metric external profile: 60-degree flanks, P/8 crest,
    # rounded root R=H/6, radial depth 17H/24. No tolerance class applied.
    fundamental_height = math.sqrt(3) * pitch / 2
    root = major - 17 * fundamental_height / 24
    # Match reference relief proportions, adjusting its diameter with the thread.
    neck = major - 0.216
    shoulder_end = -shoulder_length
    tip = shoulder_end - extension
    runout = shoulder_end - 0.5

    # Axial silhouette: head chamfer, shoulder chamfer, radiused relief and tip.
    points = [(0, 2), (1.7375, 2), (2, 1.7375), (2, 0), (1.25, 0),
              (1.25, shoulder_end + 0.175), (1.075, shoulder_end),
              (neck + 0.25, shoulder_end)]
    edges = [Part.makeLine(V(a[0], 0, a[1]), V(b[0], 0, b[1]))
             for a, b in zip(points, points[1:])]
    # Quarter-round transition from the shoulder bearing face into the neck.
    edges.append(Part.Arc(V(neck + 0.25, 0, shoulder_end),
                          V(neck + 0.25 - 0.25 / math.sqrt(2), 0,
                            shoulder_end - 0.25 + 0.25 / math.sqrt(2)),
                          V(neck, 0, shoulder_end - 0.25)).toShape())
    tail = [(neck, shoulder_end - 0.25), (neck, runout),
            (major, runout - 0.216), (major, tip + 0.2625),
            (major - 0.2625, tip), (0, tip), (0, 2)]
    edges.extend(Part.makeLine(V(a[0], 0, a[1]), V(b[0], 0, b[1]))
                 for a, b in zip(tail, tail[1:]))
    blank = checked(Part.Face(Part.Wire(edges)).revolve(V(0, 0, 0), V(0, 0, 1), 360),
                    'revolved blank')

    # 1.5 mm across flats, 1.1 mm deep hex socket, with the original 60deg entry.
    circumradius = 1.5 / math.sqrt(3)
    poly = [V(circumradius * math.cos(math.radians(30 + 60 * i)),
              circumradius * math.sin(math.radians(30 + 60 * i)), 0.9)
            for i in range(6)]
    poly.append(poly[0])
    socket = Part.Face(Part.makePolygon(poly)).extrude(V(0, 0, 2))
    entry = Part.makeCone(0, circumradius, 1.5, V(0, 0, 0.5))
    driven = checked(blank.cut(socket.fuse(entry)).removeSplitter(), 'socket')

    # Cut a right-handed 60-degree groove; extend the tool beyond both ends.
    start = tip - pitch
    # Sweep one turn at the origin, then cut each translated turn. Older OCCT
    # versions can return an unchanged solid for a long multi-turn sweep.
    helix = Part.makeHelix(pitch, pitch, root)
    outside = major + pitch / 32
    half_outside = 7 * pitch / 16 + (outside - major) / math.sqrt(3)
    tangent_radius = major - 5 * fundamental_height / 8
    lower = V(tangent_radius, 0, -pitch / 8)
    upper = V(tangent_radius, 0, pitch / 8)
    profile = Part.Wire([
        Part.makeLine(V(outside, 0, -half_outside), lower),
        Part.Arc(lower, V(root, 0, 0), upper).toShape(),
        Part.makeLine(upper, V(outside, 0, half_outside)),
        Part.makeLine(V(outside, 0, half_outside), V(outside, 0, -half_outside))])
    cutter = Part.Wire(helix.Edges).makePipeShell([Part.Wire(profile.Edges)], True, True)
    threaded = driven
    limit = Part.makeCylinder(3, runout - start + pitch, V(0, 0, start - pitch))
    for turn in range(math.ceil((runout - start + half_outside) / pitch)):
        tool = cutter.copy()
        tool.translate(V(0, 0, start + turn * pitch))
        if start + (turn + 1) * pitch + half_outside > runout:
            tool = tool.common(limit)
        if not tool.isNull():
            threaded = threaded.cut(tool)
    threaded = checked(threaded.removeSplitter(), 'finished bolt')
    assert driven.Volume - threaded.Volume > 0.1, 'Thread cut removed no material'
    return blank, driven, threaded


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--thread-length', type=float, required=True)
    parser.add_argument('--thread-diameter', type=float, required=True)
    parser.add_argument('--pitch', type=float, required=True)
    args = parser.parse_args()
    assert args.thread_length > 1, 'Thread extension must exceed the relief length'
    report = []
    for length in (16, 18):
        name = f'D2.5xM{args.thread_diameter:g}x{length}mm_Shoulder_Bolt_T{args.thread_length:g}mm'
        blank, driven, final = make_bolt(length, args.thread_length,
                                         args.thread_diameter, args.pitch)
        doc = App.newDocument('ShoulderBolt' + str(length))
        doc.Label = name
        base = doc.addObject('PartDesign::Feature', 'RevolvedBlank')
        base.Label = 'Revolved head, shoulder and thread relief'
        base.Shape = blank
        drive = doc.addObject('PartDesign::Feature', 'HexSocket')
        drive.Label = '1.5 mm AF hex socket, 1.1 mm deep'
        drive.Shape = driven
        bolt = doc.addObject('PartDesign::Feature', 'ThreadedBolt')
        bolt.Label = name
        bolt.Shape = final
        for key, value in [('ShoulderDiameter', 2.5), ('ShoulderLength', length),
                           ('ThreadDiameter', args.thread_diameter),
                           ('ThreadPitch', args.pitch), ('ThreadExtension', args.thread_length),
                           ('ReliefLength', 0.5), ('HeadDiameter', 4),
                           ('HeadHeight', 2), ('HexAcrossFlats', 1.5), ('SocketDepth', 1.1)]:
            bolt.addProperty('App::PropertyLength', key, 'Dimensions')
            setattr(bolt, key, value)
            bolt.setEditorMode(key, 1)
        bolt.addProperty('App::PropertyString', 'Regeneration', 'Dimensions')
        bolt.Regeneration = 'Use create_bolts.py to regenerate with other dimensions.'
        doc.recompute()
        base.Visibility = False
        drive.Visibility = False
        bolt.Visibility = True
        doc.saveAs(str(OUT / (name + '.FCStd')))
        step = OUT / (name + '.step')
        final.exportStep(str(step))
        reread = Part.Shape()
        reread.read(str(step))
        checked(reread, 'STEP roundtrip')
        assert abs(reread.Volume - final.Volume) < final.Volume * 1e-6
        bb = reread.BoundBox
        # B-spline bounding boxes use their control hull; verify exact end planes
        # using vertices, and the shoulder's analytic cylinder separately.
        min_z = min(v.Point.z for v in reread.Vertexes)
        max_z = max(v.Point.z for v in reread.Vertexes)
        assert abs(min_z + length + args.thread_length) < 1e-5
        assert abs(max_z - 2) < 1e-5
        assert any(isinstance(f.Surface, Part.Cylinder) and
                   abs(f.Surface.Radius - 1.25) < 1e-6 and
                   abs(f.BoundBox.ZLength - (length - 0.175)) < 1e-5
                   for f in reread.Faces)
        mesh = OUT / (name + '.stl')
        import MeshPart
        MeshPart.meshFromShape(Shape=final, LinearDeflection=0.015,
                               AngularDeflection=0.15, Relative=False).write(str(mesh))
        report.append(dict(file=name, shoulder_length_mm=length,
                           thread_extension_mm=args.thread_length,
                           thread_major_diameter_mm=args.thread_diameter,
                           thread_pitch_mm=args.pitch, volume_mm3=final.Volume,
                           total_length_mm=max_z-min_z, valid=True, closed=True, solids=1))
        App.closeDocument(doc.Name)
    (OUT / 'validation.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
