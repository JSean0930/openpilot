"""Compare two replay outputs (base vs new). usage: analyze.py base.npy new.npy"""
import sys, numpy as np
B = np.load(sys.argv[1]); N = np.load(sys.argv[2]); t = B[:, 0]; eng = B[:, 12] != 0
assert len(B) == len(N)
ok = eng & np.isfinite(B[:, 15])
print('replay fidelity (base vs logged aTarget, engaged): |diff| P50 %.3f P90 %.3f' % tuple(np.percentile(np.abs(B[ok, 3] - B[ok, 15]), [50, 90])))
print('\n== launches (LaunchFollow starts in new)')
for i in np.where((N[1:, 13] > 0) & (N[:-1, 13] == 0))[0] + 1:
  def go(X):
    w = slice(max(i - 40, 0), i + 200); j = np.where((X[w, 4] == 0) & (X[w, 3] > 0.05))[0]
    return t[max(i - 40, 0) + j[0]] - t[i] if len(j) else np.nan
  k = lambda d: min(i + d, len(B) - 1)
  print('t=%7.1f d=%4.1f | go base %+.2f new %+.2f s | a +0.5s %.2f/%.2f +1s %.2f/%.2f +2s %.2f/%.2f | LF %.1fs' % (
        t[i], B[i, 9], go(B), go(N), B[k(10), 3], N[k(10), 3], B[k(20), 3], N[k(20), 3], B[k(40), 3], N[k(40), 3], N[i:i + 200, 13].sum() * 0.05))
# base launches with no LaunchFollow: radar lead pulls away from standstill
st = eng & (B[:, 1] < 0.1) & (B[:, 7] > 0) & (B[:, 8] > 0)
cand = np.where(st[1:] & (B[1:, 10] > 0.35) & (B[:-1, 10] <= 0.35))[0] + 1
print('standstill radar-lead pull-aways:', len(cand), ' covered by LaunchFollow within 2 s:',
      sum(N[c:c + 40, 13].any() for c in cand))
print('\n== steady following (radar lead, |vRel|<1, v>3)')
f = eng & (B[:, 7] > 0) & (B[:, 8] > 0) & (np.abs(B[:, 11]) < 1) & (B[:, 1] > 3)
for lo, hi in [(3, 8.33), (8.33, 13.89), (13.89, 19.44), (19.44, 40)]:
  s = f & (B[:, 1] >= lo) & (B[:, 1] < hi)
  if s.sum() < 20: continue
  print('%3.0f-%3.0f km/h n%5d  logged gap %.1f m / %.2f s | MPC a base %+.2f new %+.2f | output a base %+.2f new %+.2f | T new %.2f' % (
        lo * 3.6, hi * 3.6, s.sum(), np.median(B[s, 9]), np.median(B[s, 9] / B[s, 1]), np.median(B[s, 6]), np.median(N[s, 6]),
        np.median(B[s, 3]), np.median(N[s, 3]), np.median(N[s, 14])))
print('\n== safety (new - base output accel while closing on lead)')
m = eng & (B[:, 7] > 0); closing = m & ((B[:, 10] - B[:, 1]) < -0.5); d = N[:, 3] - B[:, 3]
ttc = B[:, 9] / np.maximum(B[:, 1] - B[:, 10], 0.01)
for lab, s in [('closing', closing), ('closing & TTC<4s', closing & (ttc < 4)), ('closing & d<10m', closing & (B[:, 9] < 10))]:
  if s.sum(): print('%-18s n%5d  P50 %+.2f P90 %+.2f max %+.2f | min accel base %.2f new %.2f' % (lab, s.sum(), *np.percentile(d[s], [50, 90]), d[s].max(), B[s, 3].min(), N[s, 3].min()))
s = eng & (B[:, 7] > 0) & (B[:, 10] < 0.3) & (B[:, 1] > 0.5) & (B[:, 1] < 3)
if s.sum(): print('approaching stopped lead n%d  accel base P50 %.2f new %.2f' % (s.sum(), np.median(B[s, 3]), np.median(N[s, 3])))
print('LaunchFollow active frames %d, starts %d' % (int(N[eng, 13].sum()), int(((N[1:, 13] > 0) & (N[:-1, 13] == 0)).sum())))
