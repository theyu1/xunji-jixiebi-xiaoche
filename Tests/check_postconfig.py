from check_native_sim import Sim,BLACK,S,status
from struct import unpack
def gate(s):
 return bool(s.m.mem_read(S['g_launch_requalifying'],1)[0])
def run_case(mode,expect,period=500,pause=1100):
 s=Sim()
 s.stale_on_config=True
 at=None;seen=0
 for t in range(10,25001,10):
  if at is None:
   if t%period==0:s.rx(0,b'$MAll:0,0,0,0#')
  else:
   d=t-at
   if gate(s):assert not s.pwm and status(s)[0]==0,('premature drive',mode,d)
   else:assert seen>=4,('issued launch before fresh proof',mode,d,seen)
   if mode=='pa0' and d==100:s.call('Offline_KeyEdge')
   if mode in ('recover','bad_recover') and d>pause and (d-pause)%period==0:
    seen+=1;s.rx(0,b'$MAll:0,0,0,0#')
   elif mode=='bad_recover' and d in (200,300):
    s.rx(0,b'$MAll:0,0,,0#')
   elif mode=='all_bad' and d%100==0:
    s.rx(0,b'$MAll:0,0,,0#')
   elif mode=='too_slow' and d%560==0:
    s.rx(0,b'$MAll:0,0,0,0#')
   elif mode=='moving' and d%500==0:
    seen+=1;s.rx(0,('$MAll:0,0,%d,0#'%(-4*seen)).encode())
  s.tick(t,BLACK,None)
  if at is None and gate(s):
   at=t; assert not status(s)[0] and status(s)[1]==0 and status(s)[7]==0
   assert not s.pwm
  if s.phase()[0] in (5,99):break
 assert at is not None
 if expect:
  assert s.phase()==(99,expect),(mode,s.phase(),status(s))
  assert not s.pwm
  s.run(s.now+210,enc=None)
  assert s.camera[-1][1][4]==192+expect
 else:
  assert s.phase()==(5,0),(mode,s.phase(),status(s),seen)
  assert seen>=4,(mode,seen)
  s.tick(s.now+10,BLACK,None);s.check_launch()
  assert s.pwm[0][0]>=at+pause+4*period, (mode,s.pwm[0],at,seen)
 print('PASS postconfig',mode,s.phase(),'ms',s.now-at,'fresh frames',seen)
if __name__=='__main__':
 run_case('recover',0)
 run_case('bad_recover',0)
 run_case('no_frame',51)
 run_case('too_slow',52)
 run_case('all_bad',53)
 run_case('moving',54)
 run_case('pa0',1)
