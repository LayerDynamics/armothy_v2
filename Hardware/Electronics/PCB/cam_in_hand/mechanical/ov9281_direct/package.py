"""OV09281-H64A nominal mechanical envelope. FreeCAD Python, output STEP path as argv[1]."""
import FreeCAD as App
import Part
import sys
V=App.Vector
# v1.1 figures 8-1 and 9-1. Top view, y up. Solder and glass simplified.
def plate(w,h,z,t,x=0,y=0):
    return Part.makeBox(w,h,t,V(x-w/2,y-h/2,z))
parts=[plate(5.237,4.463,.13,.135),plate(2.56,1.6,.265,.001,.2475,-.036),
       plate(5.237,4.463,.266,.449)]
for i in range(8):
    for j in range(8):
        parts.append(Part.makeCylinder(.125,.13,V(.64*(i-3.5),.5*(j-3.5),0)))
package=Part.makeCompound(parts)
assert package.isValid()
package.exportStep(sys.argv[1])
