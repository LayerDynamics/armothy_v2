"""FreeCAD Python. Nominal OVM9284 package bounds only, never use for production."""
import FreeCAD as App
import Part
from pathlib import Path
# OMNIVISION presentation p7. Recess represents optics schematically.
v=App.Vector
body=Part.makeBox(6.5,6.5,6.2,v(-3.25,-3.25,0))
body=body.cut(Part.makeCylinder(2.25,.5,v(0,0,5.8)))
assembly=Part.makeCompound([body,Part.makeCylinder(1.65,.28,v(0,0,5.8))])
assert assembly.isValid()
assembly.exportStep(str(Path(__file__).resolve().parent/'ArmothyVision.3dshapes'/'OVM9284-envelope.step'))
