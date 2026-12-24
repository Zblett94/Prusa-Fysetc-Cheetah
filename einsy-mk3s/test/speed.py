# 0.20mm SPEED @MK3 like print: squares and rounded shapes, layers of about 30 s (nominal), M220 speeds the slow filler up
import math,random,sys
random.seed(3); out=[]; w=out.append
mode=sys.argv[1]
for l in ['M302 S0','M83','G90','M201 X1000 Y1000 Z200 E5000','M203 X200 Y200 Z12 E120','M204 P1250 R1250 T1250','M205 X8 Y8 Z0.4 E4.5','M900 K0.05',
 'M976 S%d P200 A4000'%(mode!='off'),'G1 Z0.2 F720','G1 X20 Y20 F10800','G1 X30 E0.3 F1200','G1 Z0.4 F720','M976','M204 S1000','M220 S900','G1 X70 E1.36 F80','M220 S100']: w(l)
E=.0339
def go(x,y,p,v,e=True):
    d=math.hypot(x-p[0],y-p[1]); w('G1 X%.3f Y%.3f%s F%d'%(x,y,' E%.5f'%(d*E) if e else '',v*60)); p[0],p[1]=x,y
p=[70,20]
for v in (184,184): go(70+100*(p[0]<100),40,p,v)
w('G1 Z0.6 F720')
def poly(cx,cy,r,n,v):
    go(cx+r,cy,p,180,False)
    for i in range(1,n+1): go(cx+r*math.cos(2*math.pi*i/n),cy+r*math.sin(2*math.pi*i/n),p,v)
w('M204 S800')
if mode=='arc':
    for i in range(4):
        go(140,100,p,180,False); w('G3 X100 Y100 I-20 J0 E%.5f F3600'%(math.pi*20*E)); w('G3 X140 Y100 I20 J0 E%.5f F2100'%(math.pi*20*E)); p[0]=140
else:
    for r in (30,29.5): poly(120,110,r,4,60)
    poly(120,110,30,4,35); poly(120,110,20,60,60); poly(120,110,15,120,35)
    w('M204 S1000')
    for i in range(12): go(100+40*(i%2),90+i*1.1,p,184)
    go(200,190,p,180,False); go(20,190,p,180,False)
w('M400'); w('M114'); w('M976'); w('M593')
print('\n'.join(out))
