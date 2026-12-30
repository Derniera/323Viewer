from fitc import *; from details import T
import details as _d
O = json.load(open(__import__('os').path.join(__import__('os').path.dirname(__import__('os').path.abspath(__file__)), '..', 'details.json'))); I = lambda n: np.array(O[n])[::max(1, len(O[n]) // 14)]
a = lambda n, k=0: [(1, 'raw', (T[n][0], T[n][1])), (1, 'raw', (T[n][2], T[n][3]))]
C = {'b_up': ((5, I('b_up'), a('b_up')), dict(reg=.6)), 'win_f': ((16, I('win_f'), a('win_f')), dict(closed=True, reg=.3)), 'win_r': ((18, I('win_r'), a('win_r')), dict(closed=True, reg=.3)), 'quarter': ((4, I('quarter'), a('quarter')), dict(reg=.6))}
if __name__ == '__main__':
    run(C); c = json.load(open('curves.json'))
    from skin import closest; import pickle; d = pickle.load(open('skin_f.pkl', 'rb'))
    for n in C: X = np.array(c[n]); q, e, _ = closest(X, d['X'], d['F']); s = np.sign(q[:, 1] - X[:, 1]); print(n, 'inboard of skin by', np.round((s * e)[::max(1, len(X) // 12)], 0).tolist())
