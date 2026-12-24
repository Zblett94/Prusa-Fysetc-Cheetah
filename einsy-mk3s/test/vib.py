import numpy as np
from ana import pos
def osc(t,s,f,z,step=.01):
    fs=20000; T=np.arange(t[0]-.05,t[-1]+.4,1/fs); x=np.cumsum(np.histogram(t,np.append(T,T[-1]+1/fs),weights=s)[0])*step
    w=2*np.pi*f; y=x[0];v=0;Y=np.empty(len(T))
    for i in range(len(T)):
        a=w*w*(x[i]-y)-2*z*w*v; v+=a/fs; y+=v/fs; Y[i]=y
    return T,x,Y
for i,n in enumerate(['stock','ZV','MZV','EI','ZVD']):
    o=pos(f'v{i}.bin'); r=[]
    for ax,f in(('X',45),('Y',38)):
        t,s=o[ax]
        for df in (1,.9,1.1):
            T,x,Y=osc(t,s,f*df,.08)
            # peak of deviation in the 100 ms after every stop longer than 150 ms
            gaps=np.where(np.diff(t)>.15)[0]; ends=np.append(t[gaps],t[-1]); 
            p=max(abs((Y-x)[(T>e+.001)&(T<e+.1)]).max() for e in ends)
            r.append('%s %.0f Hz: %.0f um'%(ax,f*df,p*1000))
    print(n,'; '.join(r))
