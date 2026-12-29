"""Thermostat for the night's test programs: keeps them (and only them) on a few cores, fewer when the processor is hot.
Which programs: headless test browsers, and programs running in this session's scratchpad. Nothing is ended; on the lowest step they rest half of every second."""
import os,glob,time
S='/tmp/claude-1000/s/694081640471/scratchpad'; F=S+'/cores'
SETS=[([7],.5),([7],1),([6,7],1),([5,6,7],1)]             # which cores, and what part of each second they may work; small steps, the rest stays free for the owner
temp=lambda:max(int(open(p).read())/1000 for h in glob.glob('/sys/class/hwmon/hwmon*') if open(h+'/name').read().strip()=='k10temp' for p in glob.glob(h+'/temp1_input'))
def ours():
    me=os.getpid()
    for d in glob.glob('/proc/[0-9]*'):
        p=int(d[6:])
        if p==me: continue
        try:
            if os.stat(d).st_uid!=os.getuid(): continue
            a=open(d+'/cmdline').read(); exe=a.split('\0')[0]
            try: cwd=os.readlink(d+'/cwd')
            except OSError: cwd=''
            if 'claude' in os.path.basename(exe): continue
            if 'chrome-headless-shell' in exe or 'ms-playwright' in exe or ((cwd.startswith(S) or S in a) and os.path.basename(exe) in('node','python','python3','uv','ffmpeg','bash','sh')): yield p,d
        except OSError: pass
import signal,sys
signal.signal(signal.SIGTERM,lambda *a:sys.exit()); held=[]
def exe(d):
    try: return os.path.basename(os.readlink(d+'/exe'))
    except OSError: return ''
def go():
    while held:
        try: os.kill(held.pop(),signal.SIGCONT)
        except OSError: pass
level=0; avg=temp(); last=time.time(); n=0
try:
    while True:
        if n%4==0:
            t=temp(); avg=.75*avg+.25*t; cs,duty=SETS[level]; ps=list(ours())
            if time.time()-last>40:
                if avg>84 and level>0: level-=1; last=time.time()
                elif avg<74 and level<len(SETS)-1: level+=1; last=time.time()
            for p,d in ps:
                for k in glob.glob(d+'/task/*'):
                    try:
                        q=int(k.split('/')[-1])
                        if os.sched_getaffinity(q)!=set(cs): os.sched_setaffinity(q,cs)
                    except OSError: pass
                try:
                    if os.getpriority(os.PRIO_PROCESS,p)<15: os.setpriority(os.PRIO_PROCESS,p,15)
                except OSError: pass
            work=[p for p,d in ps if exe(d) in ('node','chrome-headless-shell','chrome')]
            with open(S+'/cool.log','a') as f: f.write(f'{time.strftime("%T")} {t:.0f}C avg {avg:.0f} step {level} programs {len(work)}\n')
        n+=1; time.sleep(duty)
        if duty<1:
            for p in work:
                try: os.kill(p,signal.SIGSTOP); held.append(p)
                except OSError: pass
            time.sleep(1-duty); go()
finally: go()
