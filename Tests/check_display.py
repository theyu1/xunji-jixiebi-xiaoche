"""Mock the camera, LCD, light and UART. Does not access connected hardware."""
import runpy, types, sys
from pathlib import Path
from binascii import crc_hqx
from struct import pack,unpack
from unittest.mock import patch
from contextlib import redirect_stdout
from io import StringIO
ROOT=Path(__file__).resolve().parents[1]

def command(mode,c,token):
    d=bytes((mode,c,token))
    return b'\xbb\x66'+d+pack('<H',crc_hqx(d,65535))

def check(with_screen):
    ticks=[0]; outgoing=[]; labels=[]; lights=[]
    progress=list(range(0x80,0x91))+list(range(0xc1,0xcf))
    incoming=[command(0,0,n) for n in progress]
    incoming.extend([command(1,0,9)]*5+[command(0,0,0x8e)]+[command(5,1,21)]*6)
    class Finish(Exception): pass
    def clock(*a):
        if a: return
        if not incoming: raise Finish
        ticks[0]+=100
    class Port:
        UART1=1
        def __init__(self,*a):pass
        def read(self,n):return incoming.pop(0)
        def write(self,d):outgoing.append(d);return len(d)
    class Pins:
        UART1_TXD=1
        UART1_RXD=2
        def set_function(self,*a,**kw):pass
    class LED:
        def show_rgb(self,v):lights.append(v)
    class Blob:
        def w(self):return 60
        def h(self):return 60
        def pixels(self):return 3000
        def density(self):return .83
        def rect(self):return (280,210,60,60)
        def cx(self):return 310
        def cy(self):return 240
        def payload(self):return 'red'
    def noop(*a,**kw):pass
    class Image:
        draw_rectangle=draw_cross=noop
        def find_qrcodes(self):return [Blob()]
        def find_blobs(self,thr,**kw):return [Blob()] if thr[0][2]==28 else []
        def draw_string_advanced(self,x,y,size,msg,**kw):labels.append(msg)
    class Cam:
        RGB565=0
        reset=set_framesize=set_pixformat=run=stop=noop
        def snapshot(self):return Image()
    class Disp:
        ST7701=0
        def init(*a,**kw):
            if not with_screen: raise ValueError('no LCD')
        show_image=deinit=noop
    class Media:
        init=deinit=noop
    ns=types.SimpleNamespace
    modules={'machine':ns(FPIOA=Pins,UART=Port),'media.sensor':ns(Sensor=Cam),
        'media.media':ns(MediaManager=Media),'media.display':ns(Display=Disp),
        'ybUtils.YbRGB':ns(YbRGB=LED) if with_screen else None}
    g=runpy.run_path(str(ROOT/'K230/main.py'))
    if with_screen:g['main'].__globals__.update(VIEW="LCD",USE_RGB=True)
    else:assert g["VIEW"]=="OFF" and not g["USE_RGB"]
    g['main'].__globals__.update(os=ns(exitpoint=clock,EXITPOINT_ENABLE_SLEEP=1),
        time=ns(ticks_ms=lambda:ticks[0],ticks_diff=lambda a,b:a-b,sleep_ms=noop))
    with patch.dict(sys.modules,modules),redirect_stdout(StringIO()):
        try: g['main']()
        except Finish:pass
    if with_screen:
        for k in progress:assert g['field_status'](0,k)[0] in labels
        assert 'STOP 01  PA0 STOP' in labels and 'TRACK TO CP1' in labels
        assert lights and lights[-1]==(0,0,0)
    else:assert not labels
    assert len(outgoing)==11
    for d in outgoing:
        assert len(d)==15 and d[:2]==b'\xaa\x55' and d[2] in (1,5)
        assert pack('<H',crc_hqx(d[2:13],65535))==d[13:]
    assert outgoing[4][2:7]==bytes((1,1,9,5,1))
    assert outgoing[-1][2:7]==bytes((5,1,21,6,1))
    assert unpack('<hhh',outgoing[-1][7:13])==(-330,0,10)
    print('PASS', '31 status pages' if with_screen else 'headless default, no LCD or RGB',
          '/ no idle replies / QR red / L2 XYZ / CRC')

if __name__=='__main__':
    check(True)
    check(False)
