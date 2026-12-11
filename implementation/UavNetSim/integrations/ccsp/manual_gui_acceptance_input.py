"""Scripted native GUI input for an isolated Xvfb acceptance display only."""
import os
if os.environ.get("CCSP_ISOLATED_ACCEPTANCE") != "1":
    raise RuntimeError("Run only in the dedicated acceptance Xvfb display with CCSP_ISOLATED_ACCEPTANCE=1")
import ctypes as C
import time
import sys
x=C.CDLL('libX11.so.6'); xt=C.CDLL('libXtst.so.6')
x.XOpenDisplay.argtypes=[C.c_char_p];x.XOpenDisplay.restype=C.c_void_p
d=x.XOpenDisplay(None)
if not d: raise RuntimeError('No X display')
x.XDefaultRootWindow.argtypes=[C.c_void_p];x.XDefaultRootWindow.restype=C.c_ulong
x.XQueryTree.argtypes=[C.c_void_p,C.c_ulong,C.POINTER(C.c_ulong),C.POINTER(C.c_ulong),C.POINTER(C.POINTER(C.c_ulong)),C.POINTER(C.c_uint)]
x.XFetchName.argtypes=[C.c_void_p,C.c_ulong,C.POINTER(C.c_char_p)]
x.XFree.argtypes=[C.c_void_p]
x.XSetInputFocus.argtypes=[C.c_void_p,C.c_ulong,C.c_int,C.c_ulong]
x.XRaiseWindow.argtypes=[C.c_void_p,C.c_ulong]
x.XFlush.argtypes=[C.c_void_p]
x.XStringToKeysym.argtypes=[C.c_char_p];x.XStringToKeysym.restype=C.c_ulong
x.XKeysymToKeycode.argtypes=[C.c_void_p,C.c_ulong];x.XKeysymToKeycode.restype=C.c_uint
xt.XTestFakeKeyEvent.argtypes=[C.c_void_p,C.c_uint,C.c_int,C.c_ulong]
def children(w):
 r=C.c_ulong();p=C.c_ulong();a=C.POINTER(C.c_ulong)();n=C.c_uint()
 x.XQueryTree(d,w,C.byref(r),C.byref(p),C.byref(a),C.byref(n))
 out=list(a[:n.value]);x.XFree(a);return out
def find(w):
 name=C.c_char_p();x.XFetchName(d,w,C.byref(name));s=name.value.decode(errors='replace') if name.value else ''
 if name: x.XFree(name)
 for child in children(w):
  found=find(child)
  if found:return found
 if 'CarlaUE4' in s:
  print('window',w,s,flush=True);return w
w=find(x.XDefaultRootWindow(d))
if not w:raise RuntimeError('No CarlaUE4 GUI window')
if len(sys.argv)>1 and sys.argv[1]=='list':raise SystemExit()
x.XRaiseWindow(d,w);x.XSetInputFocus(d,w,1,0);x.XFlush(d)

import json
from urllib.request import urlopen
xt.XTestFakeRelativeMotionEvent.argtypes=[C.c_void_p,C.c_int,C.c_int,C.c_ulong]
keys=['w','d','s','a','space','Shift_L']
codes={k:x.XKeysymToKeycode(d,x.XStringToKeysym(k.encode())) for k in keys}
held=None
start=time.monotonic()
yaw_pulses=0
return_pulses=0
# Native GUI input only. No file injection or pose/vehicle RPC control.
try:
 while time.monotonic()-start<600:
  try:
   with urlopen('http://127.0.0.1:8766/state',timeout=2) as r:state=json.load(r)
  except OSError:
   time.sleep(.1);continue
  if 'frame' not in state:
   time.sleep(.1);continue
  t=state['elapsed_s']
  desired=None
  # Repeated rectangle; pauses exercise release; independent vertical exercise.
  if 60<=t<252:
   offset=(t-60)%48
   if offset%12<10:desired=['w','d','s','a'][int(offset//12)]
  if 3<=t<16 or 44<=t<57:desired='space'
  if 17<=t<43:desired='Shift_L'
  if desired!=held:
   if held:xt.XTestFakeKeyEvent(d,codes[held],0,0)
   if desired:xt.XTestFakeKeyEvent(d,codes[desired],1,0)
   held=desired;x.XFlush(d)
   print(json.dumps({'elapsed_s':t,'key':held}),flush=True)
  # SDL captures relative mouse motion in small increments. Spread the
  # movement over distinct simulation frames so it reaches native GUI yaw.
  if 265<=t<270 and yaw_pulses<8 and t>=265+.5*yaw_pulses:
   xt.XTestFakeRelativeMotionEvent(d,40,0,0);x.XFlush(d);yaw_pulses+=1
   print(json.dumps({'elapsed_s':t,'mouse_dx':40}),flush=True)
  if 280<=t<285 and return_pulses<8 and t>=280+.5*return_pulses:
   xt.XTestFakeRelativeMotionEvent(d,-40,0,0);x.XFlush(d);return_pulses+=1
   print(json.dumps({'elapsed_s':t,'mouse_dx':-40}),flush=True)
  if t>=295:break
  time.sleep(.025)
 else:raise RuntimeError('Timed out waiting for manual stream')
finally:
 for code in codes.values():xt.XTestFakeKeyEvent(d,code,0,0)
 x.XFlush(d)
