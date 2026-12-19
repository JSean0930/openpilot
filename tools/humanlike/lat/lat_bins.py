import numpy as np
from importlib.machinery import SourceFileLoader
lc = SourceFileLoader('lc',__import__('os').path.join(__import__('os').path.dirname(__file__),'lat_compare.py')).load_module()
import sys
for name, pat in [a.split('=',1) for a in sys.argv[1:]]:
  D = lc.load([pat]); ok=(D['lat']>0)&(D['pressed']==0)&(D['lc']==0); e=abs(D['des']-D['act'])
  print('==',name)
  for lo,hi in [(30,60),(60,90),(90,200)]:
    for a,b in [(0.0,0.3),(0.3,0.7),(0.7,1.2),(1.2,3)]:
      m=ok&(D['kph']>=lo)&(D['kph']<hi)&(abs(D['des'])>=a)&(abs(D['des'])<b)
      if m.sum()>200: print(f'  {lo}-{hi} km/h  期望橫G {a}-{b}: 秒數 {m.sum()/100:5.0f}  |誤差| 平均 {e[m].mean():.3f}  P95 {np.percentile(e[m],95):.3f}  誤差/期望 {np.median(e[m]/np.maximum(abs(D["des"][m]),0.1)):.2f}')
