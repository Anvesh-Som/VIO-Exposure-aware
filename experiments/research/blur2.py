from blur import *
for nm, m in (('hard', ''), ('soft', S)):
    for s in Q: E, n = score('mocap-' + s, [f'abc_q/v14-baseline{m}{I}mocap-{s}'] + [f'blur/v14-baseline{m}{I}{s}-b{e}' for e in (10, 20, 30, 40)]); print(nm, s, 'mean cm', [f(x) for x in E.mean(0)], 'x native', np.round(E.mean(0) / E[:, 0].mean(), 2), 'worse starts', (E > E[:, :1]).sum(0))
for l in ('dim', 'dark'):
    for nm, m in (('hard', ''), ('soft', S)):
        table(f'exposure control, {l}, {nm} gate, median; wins of the column against adaptive', ['5 ms', '10 ms', '20 ms', 'adaptive'], [('mocap-' + s, s, [f'blur/v14-baseline{m}{I}{s}-{l}{e}' for e in ('5', '10', '20', 'adaptive')]) for s in Q], lambda j: 3)
