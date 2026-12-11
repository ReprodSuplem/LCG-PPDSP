# independent brute force for a tiny instance file
import sys, itertools
lines=open(sys.argv[1]).read().split('\n'); N,T,C,R,M=map(int,lines[0].split()); DEP=N-1
REQ=[tuple(map(int,lines[1+r].split())) for r in range(R)]
cost={}
for k in range(M):
    i,j,c=map(int,lines[1+R+k].split()); cost[(i,j)]=c
cust=[v for v in range(N) if v!=DEP]
def best_route(S):
    if not S: return 0
    best=None
    for k in range(1,len(cust)+1):
        for seq in itertools.permutations(cust,k):
            path=[DEP]+list(seq)+[DEP]
            if any((path[i],path[i+1]) not in cost for i in range(len(path)-1)): continue
            pos={v:i for i,v in enumerate(seq)}
            ok=all(REQ[r][2] in pos and REQ[r][3] in pos and pos[REQ[r][2]]<pos[REQ[r][3]] for r in S)
            if not ok: continue
            load=0
            for v in seq:
                load+=sum(REQ[r][1] for r in S if REQ[r][2]==v)-sum(REQ[r][1] for r in S if REQ[r][3]==v)
                if load>C: ok=False;break
            if not ok: continue
            c=sum(cost[(path[i],path[i+1])] for i in range(len(path)-1))
            if best is None or c<best: best=c
    return best
from functools import lru_cache
br=lru_cache(None)(lambda S: best_route(S))
opt=0
for a in itertools.product(range(T+1),repeat=R):
    tot=0; ok=True
    for t in range(1,T+1):
        S=frozenset(r for r in range(R) if a[r]==t); c=br(S)
        if c is None: ok=False;break
        tot+=sum(REQ[r][0] for r in S)-c
    if ok: opt=max(opt,tot)
print("BRUTE opt",opt)
