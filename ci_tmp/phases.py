import sys, re, numpy as np
for n in sys.argv[1:]:
    W = f'/tmp/run_{n}/'; t0 = float(open(W + 't0').read()); S = []; A = []
    for l in open(W + 'world'):
        p = l.split()
        if len(p) < 3: continue
        if p[1] == 'SPOT': continue
        if p[1] == '.':
            if len(p) == 5: A.append([float(p[0]) - t0] + [float(x) for x in p[2:]])
        else: S.append((float(p[0]) - t0, p[1], l.split('mm ')[1].strip()))
    A = np.array(A); v = np.gradient(np.convolve(np.pad(A[:, 1], 2, 'edge'), np.ones(5) / 5, 'valid'), A[:, 0]); al = [(a, b) for (a, s, _), (b, *_ ) in zip(S, S[1:] + [(A[-1, 0], '', '')]) if s in ('ALIGN', 'APPROACH')]
    away = max([abs(A[(A[:, 0] >= a) & (A[:, 0] <= b), 1] - 17.8).max() for a, b in al] + [0]); lost = sum(1 for x, y in zip(S, S[1:]) if x[1] in ('ALIGN', 'APPROACH') and y[1] == 'SEARCH_GOTO')
    print(f'== {n}:', ' '.join(f'{s}@{t:.1f}' for t, s, _ in S if t > -.5)); print('   at GRASP (beside, out, height mm):', ' '.join(x for _, s, x in S if s == 'GRASP'), '| lost while aligning', lost, '| base while aligning at most %.0f deg from the bottle, fastest %.0f deg/s' % (away, abs(v).max()), '| load', open(W + 'load').read().split()[2])
    r = open(W + 'robot.log', errors='replace').read(); e = [re.sub(r'.*\[(\d+\.\d+)\] \[Arm\w+\]: ', lambda m: '%.1f ' % (float(m[1]) - t0), l) for l in r.split('\n') if 'ArmSerial' in l and ('ERROR' in l or 'WARN' in l)]; [print('   ', x[:110]) for x in e]
