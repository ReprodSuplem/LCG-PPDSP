// Stage 1 of the two-stage exact method of Qiu et al. (2017), transferred to the location-based PPDSP:
// enumerate every elementary single-vehicle route (depot -> customers -> depot over arcs of G, each
// location at most once) together with every feasible choice of served requests (pickup before
// delivery, onboard load <= c, a request picked up at f(r) must be delivered at g(r) later on the
// route), and keep for each set of served requests the cheapest route (the column for stage 2).
// No time windows and no duration limit exist in our setting, so no time-based pruning is applied.
// Usage: qiu_stage1 <inst.txt> <time_limit_s> <routes_out.txt> [max_columns]
#include <bits/stdc++.h>
using namespace std;
typedef array<uint64_t,3> Key;                         // up to 192 requests
struct KH { size_t operator()(const Key&k) const { uint64_t h=k[0]*0x9E3779B97F4A7C15ULL^(k[1]+0x7F4A7C15ULL+(k[0]<<6))^(k[2]*0xC2B2AE3D27D4EB4FULL); return h; } };
int N,T,C,R,M,DEP; vector<int> P,Q,F,G; vector<vector<pair<int,int>>> out_arcs; vector<int> back_cost;
vector<vector<int>> pick_at, drop_at;
unordered_map<Key,long long,KH> best; size_t max_cols;
long long n_states=0, n_closed=0; bool stopped=false; const char* stop_reason="finished";
chrono::steady_clock::time_point t0; double tlim, next_report=10;
vector<char> visited; vector<char> onboard; int load=0; Key served{0,0,0}; int n_onboard=0;
inline double el(){ return chrono::duration<double>(chrono::steady_clock::now()-t0).count(); }
void check_time(){
  if((n_states & 0xFFFF)==0){ double e=el();
    if(e>=next_report){ printf("[%.0fs] states=%lld closed_routes=%lld columns=%zu\n",e,n_states,n_closed,best.size()); fflush(stdout); next_report+=10; }
    if(e>=tlim){ stopped=true; stop_reason="time limit"; } }
}
void extend(int v,long long cost);
// at node v: choose a subset of the pickups available at v (index i into pick_at[v])
void choose(int v,long long cost,size_t i){
  if(stopped) return;
  if(i==pick_at[v].size()){
    ++n_states; check_time(); if(stopped) return;
    if(n_onboard==0 && (served[0]|served[1]|served[2]) && back_cost[v]>=0){   // close the route
      ++n_closed; long long c=cost+back_cost[v];
      auto it=best.find(served);
      if(it==best.end()){ if(best.size()>=max_cols){ stopped=true; stop_reason="column cap"; return; } best.emplace(served,c); }
      else if(c<it->second) it->second=c;
    }
    extend(v,cost); return;
  }
  int r=pick_at[v][i];
  choose(v,cost,i+1);                                   // skip r
  if(stopped) return;
  if(!visited[G[r]] && load+Q[r]<=C){                   // pick r up (its delivery is still ahead)
    onboard[r]=1; n_onboard++; load+=Q[r];
    choose(v,cost,i+1);
    onboard[r]=0; n_onboard--; load-=Q[r];
  }
}
void extend(int v,long long cost){
  for(auto [w,c]:out_arcs[v]){
    if(stopped) return;
    if(w==DEP || visited[w]) continue;
    visited[w]=1;
    // mandatory deliveries at w
    vector<int> del; for(int r:drop_at[w]) if(onboard[r]) del.push_back(r);
    for(int r:del){ onboard[r]=0; n_onboard--; load-=Q[r]; served[r>>6]|=(1ULL<<(r&63)); }
    choose(w,cost+c,0);
    for(int r:del){ onboard[r]=1; n_onboard++; load+=Q[r]; served[r>>6]&=~(1ULL<<(r&63)); }
    visited[w]=0;
  }
}
int main(int argc,char**argv){
  if(argc<4){ fprintf(stderr,"usage\n"); return 1; }
  FILE*f=fopen(argv[1],"r"); tlim=atof(argv[2]); max_cols = argc>4? atoll(argv[4]) : 40000000ULL;
  if(fscanf(f,"%d %d %d %d %d",&N,&T,&C,&R,&M)!=5) return 1; DEP=N-1; if(R>192){fprintf(stderr,"R>192\n");return 1;}
  P.resize(R);Q.resize(R);F.resize(R);G.resize(R); pick_at.assign(N,{}); drop_at.assign(N,{});
  for(int r=0;r<R;r++){ if(fscanf(f,"%d %d %d %d",&P[r],&Q[r],&F[r],&G[r])!=4) return 1;
    if(F[r]!=G[r] && Q[r]<=C){ pick_at[F[r]].push_back(r); drop_at[G[r]].push_back(r);} }
  out_arcs.assign(N,{}); back_cost.assign(N,-1);
  for(int k=0;k<M;k++){ int i,j,c; if(fscanf(f,"%d %d %d",&i,&j,&c)!=3) return 1; out_arcs[i].push_back({j,c}); if(j==DEP) back_cost[i]=c; }
  fclose(f);
  visited.assign(N,0); onboard.assign(R,0); visited[DEP]=1;
  printf("instance %s: |V|=%d |T|=%d c=%d |R|=%d |E|=%d, time limit %.0f s, column cap %zu\n",argv[1],N,T,C,R,M,tlim,max_cols); fflush(stdout);
  t0=chrono::steady_clock::now();
  extend(DEP,0);
  double e=el();
  printf("STAGE1 %s after %.2f s: states=%lld closed_routes=%lld columns=%zu\n",stop_reason,e,n_states,n_closed,best.size());
  if(!stopped){
    FILE*o=fopen(argv[3],"w"); long long npos=0;
    for(auto&kv:best){ long long rev=0; vector<int> rs; for(int r=0;r<R;r++) if(kv.first[r>>6]>>(r&63)&1){rev+=P[r];rs.push_back(r);}
      if(rev-kv.second<=0) continue; npos++;
      fprintf(o,"%lld %lld %zu",rev-kv.second,kv.second,rs.size()); for(int r:rs) fprintf(o," %d",r); fprintf(o,"\n"); }
    fclose(o); printf("positive-profit columns written: %lld\n",npos);
  }
  return 0;
}
