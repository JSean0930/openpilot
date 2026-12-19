import sys, glob, numpy as np
from importlib.machinery import SourceFileLoader
lc = SourceFileLoader('lc',__import__('os').path.join(__import__('os').path.dirname(__file__),'lat_compare.py')).load_module()
import sys
for name, pat in [a.split('=',1) for a in sys.argv[1:]]:
  D = lc.load([pat]); ok = D['lat']>0
  print('==', name, '作動分鐘', ok.sum()/6000)
  for lo,hi in [(0,15),(15,30),(30,50),(50,80),(80,200)]:
    b = ok & (D['kph']>=lo)&(D['kph']<hi)
    if b.sum()==0: continue
    print(f'  {lo}-{hi} km/h 作動 {b.sum()/100:6.0f} s  |期望橫G| P50 {np.percentile(abs(D["des"][b]),50):.2f} P95 {np.percentile(abs(D["des"][b]),95):.2f}  >0.5 的秒數 {(b&(abs(D["des"])>0.5)).sum()/100:.0f}  手扶% {100*D["pressed"][b].mean():.0f}')
  # 直線分層：誤差 vs 期望 jerk
  s = ok&(D['pressed']==0)&(D['lc']==0)&(D['kph']>58)&(abs(D['des'])<0.3)&(abs(D['djerk'])<0.3)
  print(f'  直線 秒數 {s.sum()/100:.0f}  |誤差| P50 {np.percentile(abs(D["des"]-D["act"])[s],50):.3f} P95 {np.percentile(abs(D["des"]-D["act"])[s],95):.3f}  平均車速 {D["kph"][s].mean():.0f}')
  # 變道事件
  l = ok&(D['lc']>0); idx=np.where(np.diff(l.astype(int))==1)[0]
  aj = np.convolve(np.abs(np.gradient(D['act'], D['t'])), np.ones(20)/20, 'same')
  ev=[]
  for k in idx:
    e=k+1
    while e<len(l) and l[e]: e+=1
    seg=slice(k+1,e)
    ev.append((D['kph'][seg].mean(), (e-k)/100, aj[seg].max(), 100*D['pressed'][seg].mean()))
  for v,d,j,p in ev: print(f'  變道 車速 {v:5.0f}  秒數 {d:4.1f}  實際 jerk 最大 {j:5.2f}  手扶% {p:3.0f}')
