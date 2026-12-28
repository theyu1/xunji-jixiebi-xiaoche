from check_native_sim import Sim,BLACK,S,launch_sim,reach_cp1
from struct import unpack
from runpy import run_path
g=run_path(str(__import__('pathlib').Path(__file__).resolve().parents[1]/'K230/mission_reader.py'))
def snapshot(s):return unpack('<27i',s.m.mem_read(S['g_mission_diag'],108))
def report(s,reason):
 assert s.phase()==(99,56+reason),(reason,s.phase(),snapshot(s))
 assert s.get('g_mission_fault')==reason
 assert s.camera[-1][1][4]==248+reason
 r=snapshot(s)
 assert r[0:2]==(1,reason)
 buf,rows=g['decode'](s.mission_record)
 assert not buf and len(rows)==1
 item=rows[0]
 assert item[0]=='MISSION' and item[1]==248+reason and item[2]==reason
 print('PASS token',248+reason,'state',r[2],'arm last/error/yaw',r[12:15],'camera frames',r[15],'station',r[3])
 return item,r
if __name__=='__main__':
 for reason in range(2,8):
  s=launch_sim()
  s.set32(S['g_mission_state'],2)
  s.set32(S['g_last'],63);s.set32(S['g_yaw'],40);s.set32(S['g_error'],2)
  s.set32(S['g_camera_frames'],7)
  s.m.mem_write(S['g_station_wait'],b'\x01')
  s.call('fault',reason)
  s.run(s.now+400)
  item,r=report(s,reason)
  assert r[12:16]==(63,2,40,7) and s.get('g_error')==99
  assert item[13:17]==(63,2,40,7)
  assert len(s.pwm)==1
 print('PASS all six diagnostic selectors and immutable pre-shutdown snapshot')
 s,n=reach_cp1()
 for t in range(s.now+10,s.now+38000,10):
  s.tick(t,BLACK,n)
  if s.phase()[0]==99:break
 s.run(s.now+400,line=BLACK,enc=n)
 item,r=report(s,2)
 assert r[2]==3 and r[12]==64 and r[14]==90 and r[15]==0
 print('PASS actual CP1 QR timeout, captured logical arm yaw even without visual frames')
 s,n=reach_cp1();s.set32(S['g_ready'],0)
 s.run(s.now+400,line=BLACK,enc=n)
 item,r=report(s,3)
 assert r[2]==2 and r[12]==49 and r[14]==0 and not r[5]
 print('PASS actual CP1 arm readiness rejection before first motion')
 s,n=reach_cp1();s.m.mem_write(S['g_station_wait'],b'\x00')
 s.run(s.now+400,line=BLACK,enc=n)
 item,r=report(s,5)
 assert r[2]==2 and r[3]==0 and r[12]==49
 print('PASS actual CP1 station permit lost before first motion')
