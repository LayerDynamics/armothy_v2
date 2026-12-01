"""Local adapters for upstream scripts written for Camera.viewExtents.

The installed Fusion API uses getExtents/setExtents. Do not add a Python-only
attribute to the SWIG camera: it looks successful but never changes the view.
This adapter is scoped to the managed script copies, not the global adsk API.
"""
import math


def extents(camera):
    # getExtents throws on perspective cameras in current Fusion.
    import adsk.core
    if camera.cameraType != adsk.core.CameraTypes.OrthographicCameraType:
        return False, 0, 0
    return camera.getExtents()


class Camera:
    def __init__(self,camera):object.__setattr__(self,'_camera',camera)
    def __getattr__(self,name):return getattr(self._camera,name)
    def __setattr__(self,name,value):
        if name=='viewExtents':
            radius=float(value)
            if radius<=0:raise ValueError('Camera radius must be positive')
            ok,width,height=extents(self._camera)
            if ok:
                if not self._camera.setExtents(2*radius*width/height,2*radius):raise RuntimeError('Native camera extents rejected')
            else:
                direction=self._camera.target.vectorTo(self._camera.eye);direction.normalize()
                direction.scaleBy(radius/math.tan(self._camera.perspectiveAngle/2))
                point=self._camera.target.copy();point.translateBy(direction);self._camera.eye=point
        else:setattr(self._camera,name,value)
    @property
    def viewExtents(self):
        ok,width,height=extents(self._camera)
        if ok:return height/2
        return self._camera.eye.distanceTo(self._camera.target)*math.tan(self._camera.perspectiveAngle/2)


class Viewport:
    def __init__(self,viewport):object.__setattr__(self,'_viewport',viewport)
    def __getattr__(self,name):return getattr(self._viewport,name)
    @property
    def camera(self):return Camera(self._viewport.camera)
    @camera.setter
    def camera(self,value):self._viewport.camera=value._camera if isinstance(value,Camera) else value
    def saveAsImageFile(self,*args):
        import adsk
        adsk.doEvents()
        self._viewport.refresh()
        return self._viewport.saveAsImageFile(*args)


class Application:
    def __init__(self,app):self._app=app
    def __getattr__(self,name):return getattr(self._app,name)
    @property
    def activeViewport(self):return Viewport(self._app.activeViewport)


def application(app):return Application(app)
