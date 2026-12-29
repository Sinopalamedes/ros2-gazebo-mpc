"""Record only selected Linux application windows through their X11 pixmaps."""
import ctypes as C
import json
from pathlib import Path
import sys
import time
from PIL import Image

x=C.CDLL('libX11.so.6');composite=C.CDLL('libXcomposite.so.1')
P=C.c_void_p;U=C.c_ulong;I=C.c_int
x.XOpenDisplay.argtypes=[C.c_char_p];x.XOpenDisplay.restype=P
x.XDefaultRootWindow.argtypes=[P];x.XDefaultRootWindow.restype=U
x.XQueryTree.argtypes=[P,U,C.POINTER(U),C.POINTER(U),C.POINTER(C.POINTER(U)),C.POINTER(C.c_uint)]
x.XFetchName.argtypes=[P,U,C.POINTER(C.c_char_p)]
x.XFree.argtypes=[P]
x.XGetGeometry.argtypes=[P,U,C.POINTER(U),C.POINTER(I),C.POINTER(I),C.POINTER(C.c_uint),C.POINTER(C.c_uint),C.POINTER(C.c_uint),C.POINTER(C.c_uint)]
x.XGetImage.argtypes=[P,U,I,I,C.c_uint,C.c_uint,U,I];x.XGetImage.restype=P
x.XDestroyImage.argtypes=[P]
x.XSync.argtypes=[P,I]
composite.XCompositeNameWindowPixmap.argtypes=[P,U];composite.XCompositeNameWindowPixmap.restype=U
x.XFreePixmap.argtypes=[P,U]
x.XResizeWindow.argtypes=[P,U,C.c_uint,C.c_uint]
errors=[]
@C.CFUNCTYPE(I,P,P)
def handler(display,event):errors.append('X11 error');return 0
x.XSetErrorHandler.argtypes=[P];x.XSetErrorHandler(C.cast(handler,P))
d=x.XOpenDisplay(None)
assert d,'NO_X_DISPLAY'

class XImage(C.Structure):
    _fields_=[('width',I),('height',I),('xoffset',I),('format',I),('data',P),
              ('byte_order',I),('bitmap_unit',I),('bitmap_bit_order',I),('bitmap_pad',I),
              ('depth',I),('bytes_per_line',I),('bits_per_pixel',I),
              ('red_mask',U),('green_mask',U),('blue_mask',U),('obdata',P)]

def windows(parent):
    root=U();p=U();children=C.POINTER(U)();n=C.c_uint()
    if not x.XQueryTree(d,parent,C.byref(root),C.byref(p),C.byref(children),C.byref(n)):return []
    ids=[children[i] for i in range(n.value)];x.XFree(children)
    found=[]
    for wid in ids:
        name=C.c_char_p()
        if x.XFetchName(d,wid,C.byref(name)) and name.value:
            found.append(dict(id=wid,title=name.value.decode(errors='replace')));x.XFree(name)
        found.extend(windows(wid))
    return found

def grab(wid):
    root=U();xx=I();yy=I();w=C.c_uint();h=C.c_uint();b=C.c_uint();depth=C.c_uint()
    assert x.XGetGeometry(d,wid,C.byref(root),C.byref(xx),C.byref(yy),C.byref(w),C.byref(h),C.byref(b),C.byref(depth))
    errors.clear()
    pixmap=composite.XCompositeNameWindowPixmap(d,wid);x.XSync(d,0)
    if not pixmap or errors:
        if pixmap:x.XFreePixmap(d,pixmap)
        errors.clear()
        raise RuntimeError('COMPOSITE_UNAVAILABLE')
    target=pixmap
    ptr=x.XGetImage(d,target,0,0,w.value,h.value,U(-1).value,2)
    if not ptr:
        x.XFreePixmap(d,pixmap)
        raise RuntimeError('WINDOW_IMAGE_UNAVAILABLE')
    info=C.cast(ptr,C.POINTER(XImage)).contents
    assert info.bits_per_pixel==32,(info.bits_per_pixel,info.depth)
    data=C.string_at(info.data,info.bytes_per_line*info.height)
    image=Image.frombytes('RGB',(info.width,info.height),data,'raw','BGRX',info.bytes_per_line,1)
    x.XDestroyImage(ptr)
    if pixmap:x.XFreePixmap(d,pixmap)
    return image


# Only the selected client's pixmap is read. Never fall back to window/root pixels.
x.XInternAtom.argtypes=[P,C.c_char_p,I];x.XInternAtom.restype=U
x.XGetWindowProperty.argtypes=[P,U,U,C.c_long,C.c_long,I,U,C.POINTER(U),C.POINTER(I),C.POINTER(U),C.POINTER(U),C.POINTER(P)]
def owner_pid(wid):
    atom=x.XInternAtom(d,b'_NET_WM_PID',0)
    kind=U();fmt=I();count=U();remaining=U();data=P()
    status=x.XGetWindowProperty(d,wid,atom,0,1,0,0,C.byref(kind),C.byref(fmt),C.byref(count),C.byref(remaining),C.byref(data))
    try:return int(C.cast(data,C.POINTER(U))[0]) if status==0 and fmt.value==32 and count.value==1 else None
    finally:
        if data:x.XFree(data)

def owned(wid,launch_id):
    pid=owner_pid(wid)
    try:return ('VEHICLE_LAUNCH_ID='+launch_id).encode() in Path('/proc',str(pid),'environ').read_bytes().split(b'\0')
    except OSError:return False

def main():
    import argparse
    import os
    import signal
    # Rendering evidence must yield CPU time to the motion/control processes.
    os.nice(10)
    parser=argparse.ArgumentParser()
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--launch-id',required=True)
    parser.add_argument('--raise-once',action='store_true',help='Show owned existing windows without restarting simulation')
    parser.add_argument('--restore-missing',action='store_true')
    parser.add_argument('--runtime-dir',type=Path)
    parser.add_argument('--domain',type=int)
    args=parser.parse_args();args.output.mkdir(exist_ok=True)
    running=True
    def stop(*_):
        nonlocal running
        running=False
    signal.signal(signal.SIGTERM,stop);signal.signal(signal.SIGINT,stop)
    targets={'gazebo':lambda t:t=='Gazebo Sim','rviz':lambda t:t.replace('*','').endswith('.rviz - RViz')}
    if args.raise_once:
        import subprocess
        x.XMapRaised.argtypes=[P,U];x.XMapRaised.restype=I
        found=windows(x.XDefaultRootWindow(d));status={}
        for key,match in targets.items():
            candidates=[w for w in found if match(w['title']) and owned(w['id'],args.launch_id)]
            started=None
            if not candidates and args.restore_missing:
                runtime=args.runtime_dir.resolve() if args.runtime_dir else None
                if (runtime is None or runtime.name!=args.launch_id or not (runtime/'world.sdf').is_file()
                        or not (runtime/'overview.rviz').is_file() or args.domain is None or not 0<=args.domain<=232):
                    raise ValueError('INVALID_OWNED_VIEWER_RUNTIME')
                # Do not duplicate a client that is still starting but has no window yet.
                existing=False
                for entry in Path('/proc').iterdir():
                    if not entry.name.isdigit():continue
                    try:
                        raw=(entry/'cmdline').read_bytes()
                        match_process=(b'rviz2' in raw.split(b'\0')[0] if key=='rviz' else
                                       b'gz sim gui' in raw or b'gz sim -g' in raw or b'\0-g\0' in raw)
                        if match_process and ('VEHICLE_LAUNCH_ID='+args.launch_id).encode() in (entry/'environ').read_bytes().split(b'\0'):
                            existing=True;break
                    except OSError:pass
                if not existing:
                    command=(['gz','sim','-g'] if key=='gazebo' else
                             ['rviz2','-d',str(runtime/'overview.rviz'),'--ros-args','-p','use_sim_time:=true'])
                    environment=dict(os.environ,VEHICLE_LAUNCH_ID=args.launch_id,GZ_PARTITION=args.launch_id,
                                     ROS_DOMAIN_ID=str(args.domain),ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
                    with (args.output/(key+'-restore.log')).open('x') as log:
                        child=subprocess.Popen(['bash','-c','source /opt/ros/jazzy/setup.bash\nexec "$@"','viewer',*command],
                            env=environment,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
                        started=child.pid
                deadline=time.monotonic()+6
                while time.monotonic()<deadline:
                    found=windows(x.XDefaultRootWindow(d))
                    candidates=[w for w in found if match(w['title']) and owned(w['id'],args.launch_id)]
                    if candidates:break
                    time.sleep(.2)
            if len(candidates)==1:
                errors.clear();x.XMapRaised(d,candidates[0]['id']);x.XSync(d,0)
                status[key]=dict(requested=not errors,window_id=candidates[0]['id'],started_pid=started)
            else:status[key]=dict(requested=False,error='OWNED_WINDOW_NOT_UNIQUE')
        print(json.dumps(status))
        return 0 if all(row['requested'] for row in status.values()) else 1
    resized=set()
    while running:
        began=time.monotonic()
        windows_now=windows(x.XDefaultRootWindow(d))
        status={}
        for key,match in targets.items():
            try:
                candidates=[w for w in windows_now if match(w['title']) and owned(w['id'],args.launch_id)]
                if len(candidates)!=1:raise RuntimeError('OWNED_WINDOW_NOT_UNIQUE')
                window=candidates[0]
                if window['id'] not in resized:
                    x.XResizeWindow(d,window['id'],1600,900);x.XSync(d,0);resized.add(window['id'])
                capture_started=time.monotonic()
                image=grab(window['id'])
                grabbed=time.monotonic()
                temp=args.output/(key+'.tmp');image.save(temp,format='JPEG',quality=95,subsampling=0)
                os.replace(temp,args.output/(key+'.jpg'))
                status[key]=dict(available=True,window_id=window['id'],title=window['title'],width=image.width,height=image.height,jpeg_quality=95,
                    grab_ms=(grabbed-capture_started)*1000,encode_write_ms=(time.monotonic()-grabbed)*1000,
                    target_fps=10,cycle_processing_ms=(time.monotonic()-began)*1000)
            except (RuntimeError,AssertionError,ValueError,OSError,StopIteration) as error:
                status[key]=dict(available=False,error=str(error) or type(error).__name__)
        temp=args.output/'status.tmp';temp.write_text(json.dumps(status))
        os.replace(temp,args.output/'status.json')
        time.sleep(max(0,.1-(time.monotonic()-began)))

if __name__=='__main__':sys.exit(main())
