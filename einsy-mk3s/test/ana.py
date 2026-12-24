import numpy as np,sys
def load(fn):
    r=np.fromfile(fn,dtype=np.uint64); t=(r>>np.uint64(3)).astype(np.int64); a=((r>>np.uint64(1))&np.uint64(3)).astype(int); d=(r&np.uint64(1)).astype(int); return t/16e6,a,d
# axis: dir pin value for +, steps/mm
def pos(fn):
    t,a,d=load(fn); o={}
    # sign convention resolved from final counts by caller
    for i,n in enumerate('XYZE'):
        m=a==i; o[n]=(t[m],np.where(d[m]==1,1,-1))
    return o
if __name__=='__main__':
    for fn in sys.argv[1:]:
        o=pos(fn); print(fn)
        for n,(t,s) in o.items():
            if len(t)<2: print(n,len(t)); continue
            dt=np.diff(t)*1e6; same=s[1:]==s[:-1]
            print(n,'steps',len(t),'net',s.sum(),'min gap %.1f us'%dt.min(),'t %.4f..%.4f'%(t[0],t[-1]),'reversal min gap %.1f'%(dt[~same].min() if (~same).any() else -1))
