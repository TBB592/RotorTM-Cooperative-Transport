from pathlib import Path
import sys,json,subprocess,time
from run_phase1_fixes import run_case,specifications
if __name__=='__main__':
 out=Path(sys.argv[1]);out.mkdir(parents=True,exist_ok=True)
 if len(sys.argv)>2:
  kind=sys.argv[2];h=float(sys.argv[3]);c=dict(specifications()[5 if kind=='symmetric' else 11]);c['substep']=h;c['name']=kind+'_h'+str(h)
  p=out/c['name']
  if p.exists():raise FileExistsError('Preserve old refinement results')
  run_case(p,c)
 else:
  jobs=[]
  for kind in ['symmetric','eccentric']:
   for h in [.0005,.00025]:jobs.append((kind,h))
  for start in range(0,len(jobs),2):
   running=[]
   for kind,h in jobs[start:start+2]:
    log=(out/(kind+'_'+str(h)+'.log')).open('w');p=subprocess.Popen([sys.executable,__file__,str(out),kind,str(h)],stdout=log,stderr=subprocess.STDOUT);running.append((p,log))
   for p,log in running:p.wait();log.close()
