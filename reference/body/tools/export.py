import pickle, json, numpy as np
import os; R=os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '')
d=pickle.load(open('skin_f.pkl','rb')); np.savez_compressed(R+'skin.npz', X=d['X'].astype(np.float32), F=d['F'].astype(np.int32), q=d['q'].astype(np.float32), ctr=d['ctr'])
N=json.load(open('network_f.json')); n=json.load(open('network.json')); N['fen_seam']=n['fen_seam']; json.dump({k:dict(p=np.round(v['p'],1).tolist(),gap=v['gap'],crease=v['crease']) for k,v in N.items()}, open(R+'lines.json','w'), separators=(',',':'))
