# evenness of the steps: compares every gap with the local median (python3 jit.py trace.bin ...)
import numpy as np,sys
from ana import load
for fn in sys.argv[1:]:
    t,a,d=load(fn); print(fn)
    for i,n in ((0,'X'),(1,'Y')):
        q=t[a==i]; g=np.diff(q)*1e6; k=len(g)
        med=np.array([np.median(g[max(0,j-7):j+8]) for j in range(k)]); r=g/med
        print(n,'steps',k+1,'gaps <0.7x local median:',(r<.7).sum(),' <0.3x:',(r<.3).sum(),' >1.3x:',((r>1.3)&(r<20)).sum())
        for lo,hi in((0,150),(150,350),(350,700),(700,1300),(1300,2500),(2500,4000)):
            m=(1e6/med>=lo)&(1e6/med<hi)&(r<20)
            if m.sum()>20: print('   %4d-%4d steps/s: n %5d  sd %.2f%%  1%%/99%% %.2f / %.2f  min %.2f max %.2f'%(lo,hi,m.sum(),100*np.std(r[m]),*np.percentile(r[m],[1,99]),r[m].min(),r[m].max()))
        for j in np.where(r<.7)[0][:8]: print('     t=%.5f gaps'%q[j],np.round(g[max(0,j-3):j+4]).astype(int))
