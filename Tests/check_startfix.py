from check_native_sim import Sim, BLACK, status, S
from struct import unpack
from pathlib import Path
def diag(s):
 # extra nine scalar fields appended after original 43-word Watch
 return unpack('<9I',s.m.mem_read(S['g_wheels']+172,36))
def test_case(period,late=0,mode='static',expect=0):
 s=Sim()
 seq=0
 for t in range(10,27001,10):
  if period and t>=late and (t-late)%period==0:
   seq+=1
   if mode=='bad':
    s.rx(0,b'$MAll:0,0,,0#')
   elif mode=='moving':
    # M3 creep; must NOT count as quiet even at the low CPM equivalent.
    s.rx(0,('$MAll:0,0,%d,0#'%(-seq*4)).encode())
   else:
    s.rx(0,b'$MAll:0,0,0,0#')
  s.tick(t,BLACK,None)
  if s.phase()[0] in (99,5): break
 if expect:
  assert s.phase()==(99,expect),(period,late,mode,s.phase(),diag(s))
  assert s.cmd(0x9a)==[] and not s.pwm
  s.run(s.now+210,enc=None)
  assert s.camera[-1][1][4]==192+expect
 else:
  assert s.phase()==(5,0),(period,late,mode,s.phase(),diag(s))
  s.tick(s.now+10,BLACK,None)
  s.check_launch()
 print('PASS',period,'ms, late',late,mode,s.phase(),'diag',diag(s),'config',len(s.config))
 return s
if __name__=='__main__':
 for p in (40,260,400,500,540):test_case(p)
 s=test_case(500,late=3500)
 assert len([d for t,d in s.config if d.startswith(b'$mtype:')])>=3
 s=test_case(None,expect=46)
 assert len([d for t,d in s.config if d.startswith(b'$mtype:')])>=3
 test_case(560,expect=47)
 test_case(100,mode='bad',expect=48)
 test_case(500,mode='moving',expect=49)
 for label,s in [('PA0 high at boot',Sim(pressed=True)),('PA0 early edge',Sim())]:
  if label=='PA0 early edge':s.call('Offline_KeyEdge')
  s.run(2000)
  assert s.phase()==(99,1) and not s.pwm and not s.cmd(0x9a)
  print('PASS',label)
