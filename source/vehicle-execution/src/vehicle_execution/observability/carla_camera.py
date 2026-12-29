"""Latest-frame RGB observer; no control and no simulation ticks."""
from io import BytesIO
import json
import queue
import threading
import time
from PIL import Image


class CameraWorld:
    def __init__(self,world,sdk,directory):
        self.world,self.sdk,self.directory=world,sdk,directory
        self.camera=None;self.errors=[];self.frames=0
        self.pending=queue.Queue(maxsize=1);self.done=threading.Event()
        self.worker=threading.Thread(target=self.encode,daemon=True);self.worker.start()

    def __getattr__(self,name):return getattr(self.world,name)

    def try_spawn_actor(self,blueprint,transform):
        vehicle=self.world.try_spawn_actor(blueprint,transform)
        if vehicle is None:return None
        try:
            bp=self.world.get_blueprint_library().find('sensor.camera.rgb')
            for key,value in dict(image_size_x='960',image_size_y='540',fov='90',sensor_tick='0.1').items():
                bp.set_attribute(key,value)
            self.camera=self.world.spawn_actor(bp,self.sdk.Transform(
                self.sdk.Location(x=-7.,z=4.),self.sdk.Rotation(pitch=-20.)),attach_to=vehicle)
            self.camera.listen(self.receive)
            return vehicle
        except Exception:
            vehicle.destroy();raise

    def receive(self,image):
        value=(image.frame,image.timestamp,bytes(image.raw_data),image.width,image.height)
        try:self.pending.put_nowait(value)
        except queue.Full:
            try:self.pending.get_nowait()
            except queue.Empty:pass
            try:self.pending.put_nowait(value)
            except queue.Full:pass

    def encode(self):
        while not self.done.is_set() or not self.pending.empty():
            try:frame,stamp,raw,width,height=self.pending.get(timeout=.1)
            except queue.Empty:continue
            try:
                rgb=Image.frombytes('RGB',(width,height),raw,'raw','BGRX')
                output=BytesIO();rgb.save(output,format='JPEG',quality=80)
                pending=self.directory/'camera.tmp'
                pending.write_bytes(output.getvalue());pending.replace(self.directory/'camera.jpg')
                meta=self.directory/'camera-meta.tmp'
                meta.write_text(json.dumps(dict(frame=frame,world_sim_time_s=stamp,received_wall_s=time.time())))
                meta.replace(self.directory/'camera-meta.json');self.frames+=1
            except Exception as exc:self.errors.append(str(exc))

    def close(self):
        if self.camera is not None and self.camera.is_alive:
            try:self.camera.stop()
            except Exception as exc:self.errors.append('camera stop: '+str(exc))
            try:
                if not self.camera.destroy():self.errors.append('CAMERA_DESTROY_FAILED')
            except Exception as exc:self.errors.append('camera destroy: '+str(exc))
        self.done.set();self.worker.join(3.)
        if self.worker.is_alive():self.errors.append('CAMERA_WORKER_CLOSE_TIMEOUT')


class CameraClient:
    def __init__(self,client,sdk,directory,*,world=None):
        self.client=client;self.world=CameraWorld(client.get_world() if world is None else world,sdk,directory)
    def __getattr__(self,name):return getattr(self.client,name)
    def get_world(self):return self.world
