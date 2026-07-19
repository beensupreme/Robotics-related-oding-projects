import math
import traceback
import adsk.core
import adsk.fusion
# import adsk.cam

app = adsk.core.Application.get()
ui  = app.userInterface

def run(_context: str):

    try:
        N = 21
        Db = 50.1

        Dr = Db * (N+1)/N 

        R = Db/2 

        Dg = Dr/(N+1) 

        Rr = Dg/2 

        E = 0.8

        design = adsk.fusion.Design.cast(app.activeProduct)
        rootComp = design.rootComponent
        sketch = rootComp.sketches.add(rootComp.xYConstructionPlane)

        pts = adsk.core.ObjectCollection.create()
        
        for i in range(2001):
            t = (i / 2000) * 2 * math.pi * N
 
            x = (R * math.cos(t)) - (Rr * math.cos(t + math.atan2(math.sin((1 - N) * t), ((R / (E * N)) - math.cos((1 - N) * t))))) - (E * math.cos(N * t))
            y = (-R * math.sin(t)) + (Rr * math.sin(t + math.atan2(math.sin((1 - N) * t), ((R / (E * N)) - math.cos((1 - N) * t))))) + (E * math.sin(N * t))
            
            pts.add(adsk.core.Point3D.create(x/10, y/10, 0))

        sketch.sketchCurves.sketchFittedSplines.add(pts)
    except:
        app.log(f'a:\n{traceback.format_exc()}')
