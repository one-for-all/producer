"""Regenerate tests/fixtures/demo.step -- the assembly the Rust tests pin.

Needs CadQuery (`pip install cadquery`, Python 3.10-3.12). The output is
committed, so nothing in `cargo test` or the web build ever needs Python;
run this only when the fixture itself should change, and update the
expectations in tests/demo.rs to match.

    python tools/make_fixture.py

The assembly is two plates, a PCB on standoffs and a handful of M3 hardware,
with the mistakes the checker is meant to find built in on purpose:

  corner (-24,-14), (-24,14)  screw + washer + nut, all correct
  corner ( 24,-14)            holes line up but nothing is fitted  -> inferred
  corner ( 24, 14)            top hole drawn 0.6 mm off            -> misaligned
                              (its hardware carries bare McMaster numbers, so
                              it is recognised by shape, not by name)
  (-8, 8)                     screw into a tapped O2.5 hole, correct
  ( 8, 8)                     same, but the clearance hole is O4.5 -> oversized
  (+-8,-8)                    PCB on hex standoffs, screwed from both sides

and beside the plates, a linkage whose parts are meant to turn:

  (45, 0)   bracket and link on a D2.5 x M2 shoulder bolt + lock nut; its
            8 mm shoulder ends flush with the 8 mm stack -> the lock nut is
            left backed off
  (75, 0)   link and rocker, O2.7 holes with nothing in them -> a pivot,
            so a shoulder screw is inferred rather than a screw and nut;
            a 6 mm one for the 6 mm stack, its lock nut backed off
"""

import math
import os

import cadquery as cq

HEX = 1 / math.cos(math.radians(30))  # across-flats -> circumscribed


def screw(d, length, head_d, head_h, socket_af):
    head = cq.Workplane("XY").circle(head_d / 2).extrude(head_h)
    head = (
        head.faces(">Z").workplane().polygon(6, socket_af * HEX).cutBlind(-head_h / 2)
    )
    shaft = cq.Workplane("XY").circle(d / 2).extrude(-length)
    return head.union(shaft)


def shoulder_screw(shoulder_d, shoulder_l, d, thread_l, head_d, head_h, socket_af):
    head = cq.Workplane("XY").circle(head_d / 2).extrude(head_h)
    head = (
        head.faces(">Z").workplane().polygon(6, socket_af * HEX).cutBlind(-head_h / 2)
    )
    shoulder = cq.Workplane("XY").circle(shoulder_d / 2).extrude(-shoulder_l)
    thread = (
        cq.Workplane("XY").workplane(offset=-shoulder_l).circle(d / 2).extrude(-thread_l)
    )
    return head.union(shoulder).union(thread)


def nut(af, height, bore):
    return cq.Workplane("XY").polygon(6, af * HEX).circle(bore / 2).extrude(height)


def washer(od, bore, t):
    return cq.Workplane("XY").circle(od / 2).circle(bore / 2).extrude(t)


def plate(w, h, t, holes):
    p = cq.Workplane("XY").box(w, h, t, centered=(True, True, False))
    for x, y, d in holes:
        p = p.faces(">Z").workplane(origin=(0, 0, t)).pushPoints([(x, y)]).hole(d)
    return p


base = plate(
    60, 40, 4,
    [(-24, -14, 3.4), (-24, 14, 3.4), (24, -14, 3.4), (24, 14, 3.4),
     (-8, 8, 2.5), (8, 8, 2.5), (-8, -8, 6.5), (8, -8, 6.5)],
)
top = plate(
    60, 40, 3,
    [(-24, -14, 3.4), (-24, 14, 3.4), (24, -14, 3.4), (24.6, 14, 3.4),
     (-8, 8, 3.4), (8, 8, 4.5), (-8, -8, 3.4), (8, -8, 3.4)],
)
pcb = cq.Workplane("XY").box(30, 16, 1.6, centered=(True, True, False))
pcb = pcb.faces(">Z").workplane(origin=(0, 0, 1.6)).pushPoints([(-8, 0), (8, 0)]).hole(3.2)

m3x12 = screw(3, 12, 5.5, 3, 2.5)
m3x8 = screw(3, 8, 5.5, 3, 2.5)
m3x6 = screw(3, 6, 5.5, 3, 2.5)
m3nut = nut(5.5, 2.4, 2.5)
m3washer = washer(7, 3.2, 0.5)
standoff = nut(5.5, 10, 2.5)

assy = cq.Assembly(name="demo-robot")
L = cq.Location
assy.add(base, name="Base plate", loc=L((0, 0, 0)), color=cq.Color(0.55, 0.6, 0.68))
assy.add(top, name="Top plate", loc=L((0, 0, 4)), color=cq.Color(0.7, 0.72, 0.76))
assy.add(pcb, name="Controller PCB", loc=L((0, -8, 17)), color=cq.Color(0.1, 0.45, 0.2))

steel = cq.Color(0.2, 0.2, 0.22)
zinc = cq.Color(0.75, 0.75, 0.7)
brass = cq.Color(0.8, 0.65, 0.3)

# Two correct corners: screw from above, washer under the head, nut below.
for i, (x, y) in enumerate([(-24, -14), (-24, 14)]):
    assy.add(m3washer, name=f"ISO 7089 M3 washer:{i+1}", loc=L((x, y, 7)), color=zinc)
    assy.add(m3x12, name=f"ISO 4762 M3x12:{i+1}", loc=L((x, y, 7.5)), color=steel)
    assy.add(m3nut, name=f"ISO 4032 M3 nut:{i+1}", loc=L((x, y, -2.4)), color=zinc)

# The misaligned corner, named the way a McMaster download is.
# Fresh shapes, so they export as products of their own under these names.
assy.add(screw(3, 12, 5.5, 3, 2.5), name="91290A117", loc=L((24, 14, 7)), color=steel)
assy.add(nut(5.5, 2.4, 2.5), name="90591A250", loc=L((24, 14, -2.4)), color=zinc)

# Screws into the tapped holes.
assy.add(m3x8, name="M3x8 SHCS:1", loc=L((-8, 8, 7)), color=steel)
assy.add(m3x8, name="M3x8 SHCS:2", loc=L((8, 8, 7)), color=steel)

# PCB on standoffs: one screw down through the PCB, one up through the top
# plate with its head sitting in the base plate's access hole.
for i, x in enumerate([-8, 8]):
    assy.add(standoff, name=f"M3x10 hex standoff:{i+1}", loc=L((x, -8, 7)), color=brass)
    assy.add(m3x6, name=f"M3x6 SHCS:{2*i+1}", loc=L((x, -8, 18.6)), color=steel)
    assy.add(
        m3x6, name=f"M3x6 SHCS:{2*i+2}",
        loc=L((x, -8, 4), (1, 0, 0), 180), color=steel,
    )

# The linkage: a bracket, a link pinned to it, and a rocker pinned to the
# link. They meet only at those pins, so they turn about them.
bracket = plate(10, 10, 5, [(0, 0, 2.7)])
link = plate(36, 6, 3, [(-15, 0, 2.7), (15, 0, 2.7)])
rocker = plate(24, 6, 3, [(-9, 0, 2.7)])
assy.add(bracket, name="Pivot bracket", loc=L((45, 0, 0)), color=cq.Color(0.55, 0.6, 0.68))
assy.add(link, name="Link", loc=L((60, 0, 5)), color=cq.Color(0.85, 0.55, 0.2))
assy.add(rocker, name="Rocker", loc=L((84, 0, 8)), color=cq.Color(0.3, 0.5, 0.8))
assy.add(
    shoulder_screw(2.5, 8, 2, 3.5, 4, 1.75, 1.5),
    name="D2.5xM2x8 shoulder screw", loc=L((45, 0, 8)), color=steel,
)
assy.add(nut(4, 2.7, 1.6), name="M2 lock nut", loc=L((45, 0, -2.7)), color=zinc)

out = os.path.join(os.path.dirname(__file__), "..", "tests", "fixtures", "demo.step")
assy.export(out)
print("wrote", os.path.normpath(out))
