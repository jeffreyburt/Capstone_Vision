"""Shared live camera frames; no recording or motion control.

Frame size matters for tracking rate: every frame is JPEG-encoded on the Pi, sent over WiFi and decoded and
redrawn in the browser, while the face detector (BlazeFace short range) shrinks its input to 128x128 anyway.
320x240 therefore keeps detection quality and cuts the per-frame cost to about a quarter of 640x480.
"""
import io
import math
import subprocess
import threading
import time
from pathlib import Path

DEFAULT_SIZE=(320,240)


def parse_size(text):
 """'320x240' -> (320, 240). Even sizes from 160x120 to 1280x960 (the JPEG encoder wants even sizes)."""
 try:
  width,height=(int(v) for v in str(text).lower().split('x'))
 except ValueError:
  raise ValueError('Camera size must look like 320x240') from None
 if not (160<=width<=1280 and 120<=height<=960) or width%2 or height%2:
  raise ValueError('Camera size must be even, from 160x120 to 1280x960')
 return width,height


# Exposure for the head camera. It looks up past the user into ceiling lights, so auto-exposure darkens the
# (backlit) face, and at 30 fps a dark scene gets ~30 ms exposures: chassis vibration while driving then blurs the
# face and the detector loses it. 'short' makes the auto-exposure prefer short shutter times (more gain), and
# ev (exposure compensation, stops) brightens the face against the lights. 'normal' / 0 = the libcamera defaults.
DEFAULT_EXPOSURE='short'
# Starting exposure compensation; while tracking, meter() moves it so the FACE is well exposed (it was a fixed +1,
# right for a face against ceiling lights but washing out a face lit head-on: 2026-12-04).
DEFAULT_EV=0.0
EV_RANGE=(-2.5,1.0)  # +1.5 let a dim scene run to 33 ms at gain 11+: blur
FACE_TARGET=0.5      # mean brightness (0-1) wanted for the middle of the face
CENTRE_TARGET=0.45   # ...or where the main camera says the face is, when none is found (too bright or dark to detect)
METER_INTERVAL_S=0.25
RELAX_AFTER_S=1.5    # nothing metered this long: ease exposure compensation back toward DEFAULT_EV...
RELAX_STEP=0.1       # ...by this much per METER_INTERVAL_S


class CameraFeed:
 def __init__(self,size=DEFAULT_SIZE,fps=30,exposure=DEFAULT_EXPOSURE,ev=DEFAULT_EV):
  self.size,self.fps=tuple(size),fps
  self.exposure_mode,self.ev=exposure,float(ev)
  self.exposure=None  # latest {'exposure_ms', 'gain', 'lux'} reported by the camera
  self.camera=None     # the running Picamera2 (None for USB cameras): exposure compensation is set on it
  self._metered=0.0
  self.condition=threading.Condition()
  self.frame=None
  self.updated=0
  self.status='Looking for camera…'
  self.model=None
  threading.Thread(target=self.run,daemon=True).start()
 def publish(self,frame):
  with self.condition:
   self.frame=bytes(frame);self.updated=time.time();self.status='Live';self.condition.notify_all()
 def info(self):
  with self.condition:
   return {'status':self.status,'model':self.model,'updated':self.updated,'size':list(self.size),'fps':self.fps,
           'live':bool(self.frame and time.time()-self.updated<3),
           'exposure_mode':self.exposure_mode,'ev':self.ev,'exposure':self.exposure}
 def meter(self,luma,target=FACE_TARGET,now=None):
  """Nudge exposure compensation so the face (or image centre) reaches `target` brightness. luma: its mean
  brightness 0-1 in the frame the dashboard just used. At most every METER_INTERVAL_S, by at most 0.3 stop, with a
  deadband; brightness is ~gamma 2.2 so one stop changes it by ~1.37x. Returns the new EV, or None if unchanged."""
  if self.camera is None:
   return None
  now=time.monotonic() if now is None else now
  if type(luma) not in (int,float) or not 0<luma<1:
   # Nothing to meter (no face and no aim in view): after RELAX_AFTER_S drift back toward the default, so the
   # exposure never stays stuck at an extreme while the head searches.
   if now-self._metered<RELAX_AFTER_S or now-getattr(self,'_relaxed',0.0)<METER_INTERVAL_S or self.ev==DEFAULT_EV:
    return None
   self._relaxed=now
   step=max(-RELAX_STEP,min(RELAX_STEP,DEFAULT_EV-self.ev))
   ev=round(self.ev+step,2)
  else:
   if now-self._metered<METER_INTERVAL_S:
    return None
   self._metered=now
   error=2.2*math.log2(target/min(max(luma,.02),.98))  # stops of exposure needed
   if abs(error)<.25:
    return None
   ev=round(min(EV_RANGE[1],max(EV_RANGE[0],self.ev+max(-.3,min(.3,.5*error)))),2)
  if ev==self.ev:
   return None
  try:self.camera.set_controls({'ExposureValue':ev})
  except Exception:return None
  self.ev=ev
  return ev
 def controls(self):
  """libcamera controls for the exposure settings (see DEFAULT_EXPOSURE)."""
  from libcamera import controls
  mode={'normal':controls.AeExposureModeEnum.Normal,'short':controls.AeExposureModeEnum.Short,
        'long':controls.AeExposureModeEnum.Long}[self.exposure_mode]
  return {'FrameRate':self.fps,'AeExposureMode':mode,'ExposureValue':self.ev}
 def run(self):
  while True:
   camera=None
   try:
    from picamera2 import Picamera2
    from picamera2.encoders import JpegEncoder
    from picamera2.outputs import FileOutput
    cameras=Picamera2.global_camera_info()
    if cameras:
     camera=Picamera2(cameras[0]['Num'])
     self.model=cameras[0].get('Model','Pi camera')
     try:wanted=self.controls()
     except Exception:wanted={'FrameRate':self.fps}  # older libcamera: frame rate only
     camera.configure(camera.create_video_configuration(main={'size':self.size},controls=wanted))
     self.camera=None
     owner=self
     class Output(io.BufferedIOBase):
      def write(self,buf):owner.publish(buf);return len(buf)
     camera.start_recording(JpegEncoder(),FileOutput(Output()))
     self.camera=camera
     while True:
      time.sleep(1)
      try:
       md=camera.capture_metadata()
       self.exposure={'exposure_ms':round(md.get('ExposureTime',0)/1000,2),'gain':round(md.get('AnalogueGain',0),2),
                      'lux':round(md.get('Lux',0) or 0)}
      except Exception:pass
      if not self.info()['live']:raise RuntimeError('Camera stopped delivering frames')
    else:
     # Only USB capture nodes, not the Pi's codec/ISP video devices.
     nodes=[p for p in sorted(Path('/sys/class/video4linux').glob('video*')) if 'usb' in str((p/'device').resolve()) and (p/'index').read_text().strip()=='0']
     if not nodes:raise RuntimeError('No camera detected — check connection and power')
     self.model=(nodes[0]/'name').read_text().strip()
     command=['ffmpeg','-nostdin','-loglevel','error','-f','v4l2','-i','/dev/'+nodes[0].name,'-vf',f'scale={self.size[0]}:-2','-r',str(min(15,self.fps)),'-f','image2pipe','-vcodec','mjpeg','-threads','1','-']
     with subprocess.Popen(command,stdout=subprocess.PIPE,stderr=subprocess.DEVNULL) as process:
      buffer=bytearray()
      while True:
       chunk=process.stdout.read1(16384)
       if not chunk:raise RuntimeError('USB camera stream unavailable')
       buffer.extend(chunk)
       while True:
        a=buffer.find(b'\xff\xd8');b=buffer.find(b'\xff\xd9',a+2) if a>=0 else -1
        if a<0 or b<0:break
        self.publish(buffer[a:b+2]);del buffer[:b+2]
       if len(buffer)>4_000_000:buffer.clear()
   except Exception as error:
    with self.condition:self.status=str(error);self.frame=None
   finally:
    self.camera=None
    if camera:
     try:camera.stop_recording();camera.close()
     except Exception:pass
   time.sleep(5)
