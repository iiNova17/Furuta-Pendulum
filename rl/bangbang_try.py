from bangbang_ctrl import *
for sg in (1, -1):
    P = dict(tk=0.0, thl=1.0, wdb=0.3, ecut=0.05, sgn=sg)
    t = time.time(); r = run(0.75, range(100, 112), P); print(sg, summarize(r), time.time() - t)
