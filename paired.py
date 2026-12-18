"""Paired, training-only camera placement. See REVISION.md for protocol."""
import argparse, random, math, json, time, csv
from collections import Counter
from functools import lru_cache
import numpy as np
import networkx as nx
import entropy_mm as E

def budget(h):
    return 2 if h<=3 else 3 if h<=8 else 5 if h<=15 else 10

def score(logits,misses,q):
    if not 0<q<=1: raise ValueError('Use hard mode for zero miss probability')
    return E.softmax(logits+np.asarray(misses)*math.log(q))

def metrics(p):
    a=sorted(p,reverse=True)+[0]
    return [max(0,E.entropy_norm(p)),1-a[0],1-a[0]+a[1],1-p@p]

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('routes')
    ap.add_argument('--net',default='osm.net.xml.gz')
    ap.add_argument('--seed',type=int,default=100)
    ap.add_argument('--density',type=float,default=.05)
    ap.add_argument('--limit',type=int,default=400)
    ap.add_argument('--out',default='paired')
    ap.add_argument('--rates',nargs='+',type=float,default=[0,.3])
    ap.add_argument('--maxk',type=int,default=10,choices=[10,15,20])
    a=ap.parse_args()
    N=E.load_net(a.net); L=E.build_line_graph(N); R=L.reverse(copy=False)
    V=E.load_vehroutes(a.routes,set(N.edges)); rng=random.Random(a.seed); rng.shuffle(V)
    train,test=V[:len(V)//2],V[len(V)//2:]
    cams=E.choose_cameras(train,a.density,'random',rng)
    counts=Counter(e for v in train for e in v['edges'])
    own={v['id']:Counter(v['edges']) for v in train}
    tr=E.make_segments(train,cams,rng); rng.shuffle(tr); tr=tr[:min(300,a.limit)]
    lograt=[math.log(s['dt']/E.path_cost(L,s['truth'])) for s in tr]
    mu,sig=np.mean(lograt),max(.05,np.std(lograt))
    def paths(u,v,hard,k):
        d,p=nx.bidirectional_dijkstra(L,u,v,weight='t')
        if not k:k=budget(len(p)-1)
        cut=1.6*d
        f=nx.single_source_dijkstra_path_length(L,u,cutoff=cut,weight='t')
        b=nx.single_source_dijkstra_path_length(R,v,cutoff=cut,weight='t')
        keep={i for i in f if f[i]+b.get(i,math.inf)<=cut}|{u,v}
        if hard:keep-=cams-{u,v}
        G=nx.DiGraph()
        G.add_nodes_from(sorted(keep))
        for x in sorted(keep):
            for y in sorted(L[x]):
                if y in keep:G.add_edge(x,y,t=L[x][y]['t'])
        try:return list(E.itertools.islice(nx.shortest_simple_paths(G,u,v,weight='t'),k))
        except nx.NetworkXNoPath:return []
    cached=lru_cache(4096)(paths)
    def features(s,c,train=False):
        return E.featurize(L,N,c,s['dt'],mu,sig,counts,own[s['veh']] if train else None)[0]
    X=[];Y=[]
    for s in tr:
        c=cached(s['u'],s['v'],False,10)
        if len(c)>1 and s['truth'] in c:
            X.append(features(s,c,True));Y.append(c.index(s['truth']))
    print(len(V),len(cams),len(tr),len(X),flush=True)
    models={}
    for name,cols in dict(full=range(6),noPop=range(5),noTime=[0,1,3,4,5],basic=[0,2],noDetour=[2,4,5]).items():
        xs=[x[:,cols] for x in X];sd=np.vstack(xs).std(0)+1e-9
        w=np.zeros(6);w[list(cols)]=E.fit_logit(xs,Y,sd)/sd;models[name]=w
    results=dict(args=vars(a),vehicles=len(V),cameras=len(cams),training=len(tr),fit=len(X),weights=models['full'].tolist(),runs={})
    for rate in a.rates:
        data=E.make_segments(test,cams,random.Random(a.seed+1),rate)
        random.Random(a.seed+2).shuffle(data); data=data[:a.limit]
        rows=[]
        for i,s in enumerate(data):
            u,v=s['u'],s['v']; truth=s['truth']
            short=nx.dijkstra_path(L,u,v,weight='t'); h=budget(len(nx.bidirectional_dijkstra(L,u,v,weight='t')[1])-1)
            cs=cached(u,v,False,a.maxk); hard=cached(u,v,True,10)
            options=[('K'+str(k),cs[:k],'full') for k in [1,3,5,10,15,20] if k<=a.maxk]
            options += [('hard',hard,'full'),('adaptive',cs[:h],'full'),('soft',cs[:10],'full'),('adaptiveSoft',cs[:h],'full')]
            options += [(m,cs[:10],m) for m in models if m!='full']
            for name,c,m in options:
                if c:
                    z=features(s,c)@models[m]
                    p=score(z,[len(cams.intersection(x[1:-1])) for x in c],.1) if 'soft' in name.lower() else E.softmax(z)
                    ok=c[np.argmax(p)]==truth; pm=max(p); un=metrics(p)
                else:ok=False;pm=0.;un=[1.]*4
                rows.append([i,s['veh'],len(truth)-1,int(short==truth),name,len(c),int(truth in c),int(ok),pm,*un])
        with open(f'{a.out}-{rate}.csv','w',newline='') as f:
            w=csv.writer(f);w.writerow('id vehicle gap B1 method size recall ok confidence entropy complement margin gini'.split());w.writerows(rows)
        summary={}
        for name,_,_ in options:
            sub=[r for r in rows if r[4]==name]
            n,hit,ok,pm,*U=np.array([r[5:] for r in sub]).T
            b1=np.array([r[3] for r in sub]);ids=np.array([r[1] for r in sub])
            _,idx=np.unique(ids,return_inverse=True)
            delta=np.bincount(idx,weights=ok-b1);size=np.bincount(idx)
            draw=np.random.default_rng(45).integers(len(size),size=(2000,len(size)))
            ci=np.percentile(delta[draw].sum(1)/size[draw].sum(1),[2.5,97.5])
            def avg(x):return float(x.mean()) if len(x) else None
            summary[name]=dict(n=len(n),vehicles=len(size),B1=avg(b1),top1=avg(ok),deltaCI=ci.tolist(),recall=avg(hit),conditional=avg(ok[hit>0]),absentConfidence=avg(pm[hit==0]),empty=int(sum(n==0)),highError=avg(1-ok[pm>=.95]),ece=E.ece(pm,ok),auc=[E.auroc(u,ok==0) if 0<sum(ok)<len(ok) else None for u in U],risk=[avg(1-ok[np.argsort(U[0],kind='stable')[:int(len(n)*q)]]) for q in [.25,.5,.75,1]])
        results['runs'][str(rate)]=summary
        print(rate,len(data),[(k,round(v['top1'],4)) for k,v in summary.items()],flush=True)
        with open(a.out+'.json','w') as f:json.dump(results,f,indent=2,allow_nan=False)
    times={10:[],0:[]}
    for i,s in enumerate(data[:100]):
        for k in ([10,0] if i%2 else [0,10]):
            t=time.perf_counter();paths(s['u'],s['v'],False,k);times[k].append((time.perf_counter()-t)*1000)
    results['uncached_ms']=times
    with open(a.out+'.json','w') as f:json.dump(results,f,indent=2,allow_nan=False)
if __name__=='__main__':main()
