"""One of N places in the computer for a test that draws. `import share; share.place()` waits for a free one. The place is given back when the program ends."""
import os,fcntl,time,random
_kept=[]
def place(n=1,wait=5400,quick=False):
    """quick=True: the line for pictures that take a few seconds; the other line is for long runs."""
    d='/tmp/claude-1000/s/694081640471/scratchpad/slots'+('_quick' if quick else ''); os.makedirs(d,exist_ok=True); end=time.time()+wait
    while True:
        for k in random.sample(range(n),n):
            f=open(f'{d}/{k}','w')
            try: fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
            except OSError: f.close(); continue
            _kept.append(f); return k
        if time.time()>end: return None
        time.sleep(.5)
