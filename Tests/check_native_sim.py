"""Run against a rebuilt Keil ARMCC5 AXF. Requires unicorn 2 and pyelftools.
Mocks ticks, RESET flags, PA0, incoming serial bytes and UART TX, never uses a real board.
"""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).parent/"_deps"))
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"AGV_CP1_CP2_V4Native/Tests/_deps"))
from struct import pack, unpack
from binascii import crc_hqx
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE, UC_HOOK_MEM_INVALID
from unicorn.arm_const import (UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2,
                              UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_SP)
from elftools.elf.elffile import ELFFile
ROOT=Path(__file__).resolve().parents[1]
AXF=ROOT/'MDK-ARM/AGV_CP1_CP2_V4Native_StartFix2_CP1Diag/AGV_CP1_CP2_V4Native_StartFix2_CP1Diag.axf'
with AXF.open('rb') as f:
    elf=ELFFile(f)
    sym={}
    for x in elf.get_section_by_name('.symtab').iter_symbols():
        sym.setdefault(x.name,[]).append(x['st_value'])
    rom=next(seg.data() for seg in elf.iter_segments() if seg['p_type']=='PT_LOAD')
S={k:v[0] for k,v in sym.items()}
def mask_line(mask):
    return ('$D,'+','.join('x%d:%d'%(k+1,0 if mask & (1<<k) else 1) for k in range(8))+'#').encode()
BLACK=mask_line(255)
WHITE=mask_line(0)
COLD=0x0e000000
class Sim:
    def __init__(self,reset=COLD,pressed=False,failed=0):
        m=self.m=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
        for a,n in ((0x08000000,0x80000),(0x20000000,0x20000),(0x40000000,0x30000)):
            m.mem_map(a,n)
        m.mem_write(0x08000000,rom)
        m.hook_add(UC_HOOK_MEM_INVALID,lambda m,access,address,size,value,u:(print("MEMFAIL",hex(address),hex(m.reg_read(UC_ARM_REG_PC)),hex(m.reg_read(UC_ARM_REG_SP)),self.now),False)[1])
        m.reg_write(UC_ARM_REG_SP,0x2001fff0)
        m.emu_start(S['__main']|1,S['main']&~1,count=90000)
        assert m.reg_read(UC_ARM_REG_PC)==S['main']&~1
        self.now=0
        self.arm=[]; self.camera=[]; self.pwm=[]; self.all_pwm=[]; self.config=[]; self.failed=failed; self.stale_on_config=False
        def mock(fn,handler):
            def intercept(m,a,n,u):
                res=handler()
                m.reg_write(UC_ARM_REG_R0,res or 0)
                m.reg_write(UC_ARM_REG_PC,m.reg_read(UC_ARM_REG_LR))
            m.hook_add(UC_HOOK_CODE,intercept,begin=S[fn]&~1,end=S[fn]&~1)
        def transmit():
            data=bytes(m.mem_read(m.reg_read(UC_ARM_REG_R1),m.reg_read(UC_ARM_REG_R2)))
            if m.reg_read(UC_ARM_REG_R0)==S['huart3']:
                self.arm.append((self.now,data))
                if data[1]==self.failed: return 1
            else:
                if data[:2]==b'\xbb\x68':
                    assert len(data)==48 and data[46:]==pack('<H',crc_hqx(data[2:46],65535))
                    self.mission_record=data
                    return
                if data[:2]==b'\xbb\x67':
                    assert len(data)==20 and data[18:]==pack('<H',crc_hqx(data[2:18],65535))
                    self.record=data
                    return
                assert data[:2]==b'\xbb\x66' and data[5:]==pack('<H',crc_hqx(data[2:5],65535))
                self.camera.append((self.now,data))
        def output():
            data=bytes(m.mem_read(m.reg_read(UC_ARM_REG_R0),m.reg_read(UC_ARM_REG_R1)))
            if data.startswith(b'$mtype:') or data.startswith(b'$deadzone:') or data.startswith(b'$upload:'): self.config.append((self.now,data))
            if self.stale_on_config and self.now>10000 and data.startswith(b'$upload:'):
                self.rx(0,b'$MAll:0,0,0,0#');self.stale_on_config=False
            if data.startswith(b'$pwm:'):
                vals=tuple(map(int,data[5:-1].split(b',')))
                self.all_pwm.append((self.now,vals))
                if any(vals): self.pwm.append((self.now,vals))
        mock('HAL_UART_Transmit',transmit)
        mock('uart6_send_bytes',output)
        mock('HAL_Delay',lambda:0)
        self.set32(0x40023874,reset)
        self.set32(0x40020010,int(pressed))
        for u in [0x40004c00,0x40011400]:
            self.set32(u,0xc0)
            self.set32(u+12,0x20)
        # Stub initialized TIM3 registers for gripper PWM compare.
        self.set32(S['htim3'],0x40000400)
        self.set32(0x4000042c,19999)
        for fn in ['YahboomMotor_Init','LineSensor_Init','Track_Init','Track_SetEnabled','Bench_Init','Mission_Init','Offline_Init']:
            self.call(fn)
        self.stop=None
    def set32(self,a,x):
        self.m.mem_write(a,pack('<I',x&0xffffffff))
    def get(self,k):
        return unpack('<I',self.m.mem_read(S[k],4))[0]
    def call(self,fn,*args):
        m=self.m
        for reg,val in zip((UC_ARM_REG_R0,UC_ARM_REG_R1,UC_ARM_REG_R2),(list(args)+[0,0,0])[:3]):m.reg_write(reg,val)
        m.reg_write(UC_ARM_REG_LR,0x08070001)
        try:m.emu_start(S[fn]|1,0x08070000,count=60000)
        except Exception:print("FAIL FN",fn);raise
        assert m.reg_read(UC_ARM_REG_PC)==0x08070000,(fn,hex(m.reg_read(UC_ARM_REG_PC)))
        return m.reg_read(UC_ARM_REG_R0)
    def rx(self,i,data):
        # Insert complete serial bytes upstream of the production frame parsers.
        for key in ['s_head','s_tail']: self.m.mem_write(sym[key][i],b'\0\0')
        self.m.mem_write(sym['s_ring'][i],data)
        self.m.mem_write(sym['s_head'][i],pack('<H',len(data)))
    def tick(self,t,line=BLACK,enc=0):
        self.now=t
        self.set32(S['uwTick'],t)
        if enc is not None and t%40==0:
            if isinstance(enc,int):enc=[enc]*4
            self.rx(0,('$MAll:'+','.join(map(str,enc))+'#').encode())
        if line is not None: self.rx(1,line)
        for fn in ('Offline_Service','Bench_Service','Mission_Service','YahboomMotor_Update'):self.call(fn)
        self.call('WheelFeedback_Update',self.call('YahboomMotor_GetStats'),self.call('YahboomMotor_LastRxMs'),t)
        for fn in ('TrackUart_Update','LineSensor_Update','Track_Update'):self.call(fn)
    def run(self,until,**kwargs):
        for t in range(self.now+10,until+1,10): self.tick(t,**kwargs)
    def cmd(self,n):
        return [d[0] for _,d in self.arm if d[1]==n]
    def phase(self):
        return self.get('g_offline_phase'),self.get('g_offline_fault')
    def check_launch(self):
        assert self.phase()==(5,0),self.phase()
        assert self.cmd(0x9a)==[3,2,1] and self.cmd(0xa)==[1,2,3]
        assert self.cmd(0x93)==[] and self.cmd(0xfd)==[]
        assert self.get('g_ready')==1 and self.get('g_home')==7
        assert self.get('g_mission_state')==1 and self.get('g_mission_auto')==1
        assert self.get('g_wheels') and self.pwm and all(v>0 for v in self.pwm[0][1])
        assert self.pwm[0][0]>=self.get('g_start_elapsed_ms')
    def stopped(self,reason):
        assert self.phase()==(99,reason),(reason,self.phase())
        assert self.get('g_ready')==0
        assert not self.pwm and not self.get('g_wheels')
        assert self.camera[-1][1][4]==0xc0+reason,(reason,self.camera[-1])


def status(s):
    # Native feedback watch is fixed-width 43 words; fields 0..10 are scalar.
    return unpack('<43i',s.m.mem_read(S['g_wheels'],172))
def launch_sim():
    s=Sim()
    for t in range(10,21001,10):
        s.tick(t,BLACK,0)
        if s.phase()[0] in (99,5) and s.pwm:break
    s.check_launch()
    return s
def reach_cp1(failed=None):
    s=launch_sim();begin=s.now
    for d in range(10,2400,10):
        t=begin+d
        n=-int(min(d,1150)*1.8)
        enc=[n]*4
        if failed is not None:enc[failed]=0
        line=BLACK if d<340 or d>=1150 else mask_line(60)
        s.tick(t,line,enc)
        if s.phase()[0]==99 or s.get('g_mission_state')==2:break
    return s,n
def feed_qr(s,seq):
    m,c,t=s.camera[-1][1][2:5]
    if m not in (1,2):return
    frame=bytes((m,1,t,seq,1))+pack('<3h',0,0,0)
    frame=b'\xaa\x55'+frame+pack('<H',crc_hqx(frame,65535))
    # Mission ring is separate from two motor/line rings.
    s.m.mem_write(S['ring'],frame);s.m.mem_write(S['head'],bytes((len(frame),)));s.m.mem_write(S['tail'],b'\0')
def check():
    s=launch_sim()
    print('PASS cold start exact native first PWM',s.pwm[:5])
    s,_=reach_cp1()
    print('CP1 RESULT',s.phase(),s.get('g_mission_state'),s.m.mem_read(S['g_station_wait'],1).hex(),status(s)[:11],s.now,s.pwm[-5:])
    assert s.phase()==(5,0) and s.get('g_mission_state')==2 and s.m.mem_read(S['g_station_wait'],1)==b'\x01'
    assert status(s)[9]==15 and status(s)[7]>=3
    print('PASS native route to CP1, all four previously moved and verified stopped')
    for failed in range(4):
        s,_=reach_cp1(failed)
        print('missing motor',failed+1,s.phase(),status(s)[:11])
        assert s.phase()==(99,21+failed)
    print('PASS each missing wheel including M3 latches stop')
    s=launch_sim();st=s.now;s.call('Offline_KeyEdge');s.run(st+600)
    assert s.phase()==(99,1)
    assert not [v for t,v in s.pwm if t>st]
    print('PASS PA0 latches')
    s=Sim();s.run(3000);s.run(4000,enc=None)
    assert s.phase()==(99,9) and not s.pwm
    print('PASS feedback loss aborts home/arm and inhibits PWM')
    s,n=reach_cp1()
    print('CP1 begin release sim',s.now,s.get('g_mission_state'))
    seq=0
    for t in range(s.now+10,s.now+50001,10):
        if s.camera and s.camera[-1][1][2] in (1,2) and t%80==0:
            seq=(seq+1)&255;feed_qr(s,seq)
        s.tick(t,BLACK,n)
        if s.get('g_mission_state') in (8,99) or s.phase()[0]==99:break
    print('CP1 release result',s.phase(),s.get('g_mission_state'),s.m.mem_read(S['g_station_wait'],1).hex(),s.now)
    assert s.phase()==(5,0) and s.get('g_mission_state')==8
    assert s.m.mem_read(S['g_station_wait'],1)==b'\x00'
    print('PASS QR reply, timed arm returns, mission releases CP1')
    # CP1 departure and a turn from actual sensor-mask stimuli.
    n0=n
    begin=s.now
    counts=[n0]*4
    for d in range(10,4500,10):
        if d<150:mask=60
        elif d<700:mask=240
        elif d<1800:mask=60
        else:mask=255
        vals=s.all_pwm[-1][1] if s.all_pwm else [0]*4
        if d<1800:
            for i,v in enumerate(vals):
                if v:counts[i]-=int(15 if v>0 else -15)
        s.tick(begin+d,mask_line(mask),counts)
        if s.get('g_mission_state') in (9,99) or s.phase()[0]==99:break
    print('CP2 result',s.phase(),s.get('g_mission_state'),s.m.mem_read(S['g_station_wait'],1).hex(),status(s)[:11],d)
    assert s.phase()==(5,0) and s.get('g_mission_state')==9
    assert s.m.mem_read(S['g_station_wait'],1)==b'\x02'
    assert s.call('Track_ReleaseStation',2)==0
    last=len(s.pwm);s.run(s.now+1000,line=BLACK,enc=counts)
    assert s.m.mem_read(S['g_station_wait'],1)==b'\x02' and len(s.pwm)==last
    print('PASS CP2 route and stationary gate, no unauthorized release')
    # Valid CRC color response in opposite side (left middle), Z=10.
    seq=0;begin=s.now
    for t in range(begin+10,begin+100001,10):
        if s.camera and s.camera[-1][1][2]==5 and t%80==0:
            m,c,token=s.camera[-1][1][2:5];seq=(seq+1)&255
            msg=bytes((m,c,token,seq,1))+pack('<3h',-330,0,10)
            frame=b'\xaa\x55'+msg+pack('<H',crc_hqx(msg,65535))
            s.m.mem_write(S['ring'],frame);s.m.mem_write(S['head'],bytes((len(frame),)));s.m.mem_write(S['tail'],b'\0')
        s.tick(t,BLACK,counts)
        if s.get('g_mission_state') in (16,99) or s.phase()[0]==99:break
    print('PICK',s.phase(),s.get('g_mission_state'),s.get('g_mission_slot'),s.now-begin)
    assert s.phase()==(5,0) and s.get('g_mission_state')==16 and s.get('g_mission_slot')==2
    assert len(s.pwm)==last and s.m.mem_read(S['g_station_wait'],1)==b'\x02'
    print('PASS opposite-side color query at Z10, auto pickup/return/hold, no chassis drive')
    s.run(s.now+1000,enc=None)
    assert s.phase()[0]==99 and len(s.pwm)==last
    print('PASS at-station encoder disappearance aborts arm task and keeps drive stopped')
if __name__=='__main__':check()
