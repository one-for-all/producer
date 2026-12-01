# Shoulder bolts — Ø2.5 × M2 × 16 / 18 mm

Both models use a right-hand **M2 × 0.4** thread and a **4 mm extension**
from the shoulder end to the tip. All dimensions are in millimetres.

| Dimension | 16 mm version | 18 mm version |
| --- | ---: | ---: |
| Shoulder diameter | 2.5 | 2.5 |
| Shoulder length, measured from underside of head | 16 | 18 |
| Thread nominal major diameter | 2 | 2 |
| Thread pitch | 0.4 | 0.4 |
| Extension from shoulder end to tip | 4 | 4 |
| Length beneath head | 20 | 22 |
| Overall length including head | 22 | 24 |
| Head diameter | 4 | 4 |
| Head height | 2 | 2 |
| Hex socket across flats | 1.5 | 1.5 |
| Hex socket depth | 1.1 | 1.1 |

The extension follows the supplied reference's dimensioning convention:
it includes the 0.5 mm neck/relief at the shoulder and the tip chamfer.
The head, socket, shoulder chamfer, relief length and 0.25 mm relief radius
follow the reference. The neck diameter and threaded end were enlarged for M2.
The thread has modeled helical geometry with 60° flanks and a rounded root.
It uses nominal profile dimensions; no manufacturing tolerance class is assigned.

The source file was `D2.5xM2x16mm Shoulder Bolt (1).SLDPRT`. Its actual thread
was Ø1.6 × 0.35, which has been corrected here as requested. The original file
was left unchanged.

## Files

- `.step`: solid CAD exchange models suitable for import into SolidWorks.
- `.FCStd`: FreeCAD models with the blank, socket and finished thread stages.
- `.stl`: mesh versions, in millimetres.
- `preview.png`: both models; the 16 mm version is on the left.
- `validation.json`: dimensional and solid validation results.
- `create_bolts.py`: regeneration source. Dimension properties in the FreeCAD
  files describe the generated geometry; use the script to change dimensions.

Native SolidWorks feature-history files are not included.

## Regeneration

```sh
/Applications/FreeCAD.app/Contents/Resources/bin/python create_bolts.py \
  --thread-length 4 --thread-diameter 2 --pitch 0.4
```

Both STEP files were reimported and verified as one closed, valid solid, with
matching volume and correct shoulder and overall lengths. Thread radius samples
confirm the 0.4 mm helical period and half-pitch rotation; cylindrical crest
surfaces confirm the 2 mm major diameter. Both FreeCAD files were reopened and
their final shapes checked.

The nominal thread calculations follow the external profile dimensions in
[Kennametal's ISO metric thread data](https://kthreadmilling.kennametal.com/kthreadmillingweb/Help/ISOmetric.pdf).
Rounded-root formulas are also described in
[Novel calculation methods for geometrically accurate thread depth](https://doi.org/10.1038/s41598-026-53095-1).
