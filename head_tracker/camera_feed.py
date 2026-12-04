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
# Starting exposure compensation (auto-exposure, before a face has been seen; it was a fixed +1, right for a face
# against ceiling lights but washing out a face lit head-on: 2026-12-04).
DEFAULT_EV=0.0
EV_RANGE=(-2.5,1.0)  # +1.5 let a dim scene run to 33 ms at gain 11+: blur
FACE_TARGET=0.5      # mean brightness (0-1) wanted for the middle of the face
CENTRE_TARGET=0.45   # ...or where the main camera says the face is, when none is found (too bright or dark to detect)
METER_INTERVAL_S=0.25
RELAX_AFTER_S=1.5    # nothing metered this long: ease exposure compensation back toward DEFAULT_EV...
RELAX_STEP=0.1       # ...by this much per METER_INTERVAL_S
# Face lock. Auto-exposure meters the whole picture, so when the head turned off a spot-lit face onto a dark
# background it brightened the picture up to ~25x (Robot 1, 2026-12-04: 5 ms at gain 2 -> 33 ms at gain 8); when the
# face came back it was blown out, the detector missed it and the head never re-found it. So once the face has been
# metered, auto-exposure is switched off and meter() sets shutter and gain itself, from the face. With the face gone
# the exposure holds; where the main camera says the face should be may move it at most LOCK_BAND_STOPS from the
# face's exposure. Back to auto-exposure when tracking stops (no observations for RELEASE_AFTER_S).
LOCK_BAND_STOPS=1.0
MAX_STEP_STOPS=0.6   # per metering step
STEP_GAIN=0.7        # fraction of the measured error corrected per step
SETTLE_S=0.15        # a frame captured sooner than this after an exposure change still shows the old exposure
MAX_SHUTTER_US=10000 # longer shutter only once the gain is at its top (motion blur while driving)
MIN_SHUTTER_US=100
GAIN_RANGE=(1.0,8.0)
RELEASE_AFTER_S=3.0


def split_exposure(total,fps=30):
 """Total exposure (shutter us x gain) -> (shutter us, gain): short shutter first, then gain, then longer shutter."""
 frame_us=1e6/fps
 total=min(max(total,MIN_SHUTTER_US*GAIN_RANGE[0]),frame_us*GAIN_RANGE[1])
 if total<=MAX_SHUTTER_US*GAIN_RANGE[0]:
  return int(round(total)),GAIN_RANGE[0]
 if total<=MAX_SHUTTER_US*GAIN_RANGE[1]:
  return MAX_SHUTTER_US,round(total/MAX_SHUTTER_US,3)
 return int(round(total/GAIN_RANGE[1])),GAIN_RANGE[1]


def stops_needed(luma,target):
 """Stops of exposure that take `luma` (0-1, ~gamma 2.2: one stop is ~1.37x brightness) to `target`."""
 return 2.2*math.log2(target/min(max(luma,.02),.98))


class CameraFeed:
 def __init__(self,size=DEFAULT_SIZE,fps=30,exposure=DEFAULT_EXPOSURE,ev=DEFAULT_EV):
  self.size,self.fps=tuple(size),fps
  self.exposure_mode,self.ev=exposure,float(ev)
  self.exposure=None  # latest {'exposure_ms', 'gain', 'lux', 'locked'} reported by the camera
  self.camera=None     # the running Picamera2 (None for USB cameras): exposure is set on it
  self.init_metering()
  self.condition=threading.Condition()
  self.frame=None
  self.updated=0
  self.status='Looking for camera…'
  self.model=None
  threading.Thread(target=self.run,daemon=True).start()
 def init_metering(self):
  self._metered=self._relaxed=self._seen=0.0
  self._changed=0.0        # wall time of the last exposure change (frames are stamped with wall time)
  self._ae_total=None      # shutter us x gain that auto-exposure is using (from the camera's metadata)
  self.lock=None           # shutter us x gain set by meter() while auto-exposure is off; None: auto-exposure
  self.face_total=None     # ...the part of it last set from the face
  self._meter_lock=threading.Lock()
 def publish(self,frame):
  with self.condition:
   self.frame=bytes(frame);self.updated=time.time();self.status='Live';self.condition.notify_all()
 def info(self):
  with self.condition:
   return {'status':self.status,'model':self.model,'updated':self.updated,'size':list(self.size),'fps':self.fps,
           'live':bool(self.frame and time.time()-self.updated<3),
           'exposure_mode':self.exposure_mode,'ev':self.ev,'exposure':self.exposure,'locked':self.lock is not None}
 def meter(self,luma,source='face',now=None,frame_time=None):
  """Set the exposure from the brightness of the face (source 'face') or of where the main camera says the face is
  ('aim'): luma is its mean, 0-1, in the frame the dashboard used (captured at frame_time, wall clock). None: nothing
  to measure. Called with every tracking observation. Returns what was sent to the camera, or None."""
  if self.camera is None:
   return None
  now=time.monotonic() if now is None else now
  valid=type(luma) in (int,float) and math.isfinite(luma) and 0<luma<1
  with self._meter_lock:
   self._seen=now
   if valid and frame_time is not None and frame_time<self._changed+SETTLE_S:
    return None  # that frame was taken before the last change showed
   if self.lock is None:
    if valid and source=='face' and self._ae_total:
     return self._set_manual(self._ae_total,stops_needed(luma,FACE_TARGET),now,face=True)
    return self._meter_ev(luma if valid else None,CENTRE_TARGET if source!='face' else FACE_TARGET,now)
   if not valid or now-self._metered<METER_INTERVAL_S:
    return None  # face lock with nothing to measure: hold
   return self._set_manual(self.lock,stops_needed(luma,FACE_TARGET if source=='face' else CENTRE_TARGET),now,
                           face=source=='face')
 def _set_manual(self,base,error,now,face):
  self._metered=now
  if abs(error)<.25 and self.lock is not None:
   if face:self.face_total=self.lock  # the face is right at this exposure
   return None
  total=base*2**max(-MAX_STEP_STOPS,min(MAX_STEP_STOPS,STEP_GAIN*error))
  if not face and self.face_total:  # the aim spot is only a guess at the face: stay near the face's exposure
   band=2**LOCK_BAND_STOPS
   total=min(self.face_total*band,max(self.face_total/band,total))
  shutter,gain=split_exposure(total,self.fps)
  if self.lock is not None and abs(math.log2(shutter*gain/self.lock))<.05:
   return None
  try:self.camera.set_controls({'AeEnable':False,'ExposureTime':shutter,'AnalogueGain':gain})
  except Exception:return None
  self.lock=shutter*gain
  if face:self.face_total=self.lock
  self._changed=time.time()
  return {'ExposureTime':shutter,'AnalogueGain':gain}
 def _meter_ev(self,luma,target,now):
  """Auto-exposure (no face metered yet): nudge its exposure compensation by at most 0.3 stop; with nothing to
  measure, after RELAX_AFTER_S drift back toward DEFAULT_EV so it never stays stuck at an extreme."""
  if luma is None:
   if now-self._metered<RELAX_AFTER_S or now-self._relaxed<METER_INTERVAL_S or self.ev==DEFAULT_EV:
    return None
   self._relaxed=now
   ev=round(self.ev+max(-RELAX_STEP,min(RELAX_STEP,DEFAULT_EV-self.ev)),2)
  else:
   if now-self._metered<METER_INTERVAL_S:
    return None
   self._metered=now
   error=stops_needed(luma,target)
   if abs(error)<.25:
    return None
   ev=round(min(EV_RANGE[1],max(EV_RANGE[0],self.ev+max(-.3,min(.3,.5*error)))),2)
  if ev==self.ev:
   return None
  try:self.camera.set_controls({'ExposureValue':ev})
  except Exception:return None
  self.ev=ev
  self._changed=time.time()
  return {'ExposureValue':ev}
 def release(self,now=None):
  """Back to auto-exposure (tracking stopped). Returns True if the face lock was on."""
  with self._meter_lock:
   if self.lock is None:
    return False
   self.lock=self.face_total=None
   self._changed=time.time()
   if self.camera is not None:
    try:self.camera.set_controls({'AeEnable':True,'ExposureValue':self.ev})
    except Exception:pass
   return True
 def release_if_idle(self,now=None):
  now=time.monotonic() if now is None else now
  if self.lock is not None and now-self._seen>RELEASE_AFTER_S:
   return self.release()
  return False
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
     started=time.time()
     while True:
      time.sleep(.25)
      self.release_if_idle()
      try:
       md=camera.capture_metadata()
       shutter,gain=md.get('ExposureTime',0),md.get('AnalogueGain',0)
       if self.lock is None and shutter and gain:self._ae_total=shutter*gain
       self.exposure={'exposure_ms':round(shutter/1000,2),'gain':round(gain,2),'lux':round(md.get('Lux',0) or 0),
                      'locked':self.lock is not None}
      except Exception:pass
      if not self.info()['live'] and time.time()-started>3:  # the first frame takes a moment
       raise RuntimeError('Camera stopped delivering frames')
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
    self.lock=self.face_total=self._ae_total=None  # a new camera starts on auto-exposure
    if camera:
     try:camera.stop_recording();camera.close()
     except Exception:pass
   time.sleep(5)
