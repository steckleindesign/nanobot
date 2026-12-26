// Negotiated-congestion maze router on a 0.05 mm grid, 3 signal layers (F, In2, B). Input/output: see maze.py.
#include <bits/stdc++.h>
using namespace std; typedef float f32;
int W,H,NL=3,N; struct Ob{int l,net;f32 cl;vector<pair<f32,f32>>p;f32 r;int kind;}; // kind 0 polygon (r = grow), 1 = capsule
struct Net{int cls,rid,plane;vector<vector<int>>terms;}; struct Cls{f32 w,cl,vr;};
vector<Cls>C;vector<Net>T;f32 G,VR;int nc;
vector<vector<int>>own; // per class*layer: 0 free, net+1 single blocker, -1 blocked by several / all
vector<vector<int>>vown;
inline int id(int l,int x,int y){return (l*H+y)*W+x;}
f32 segd(f32 px,f32 py,pair<f32,f32>a,pair<f32,f32>b){f32 dx=b.first-a.first,dy=b.second-a.second,L=dx*dx+dy*dy,t=L>0?((px-a.first)*dx+(py-a.second)*dy)/L:0;t=max(0.f,min(1.f,t));return hypotf(px-a.first-t*dx,py-a.second-t*dy);}
void mark(vector<int>&g,int base,const Ob&o,f32 grow){f32 x0=1e9,y0=1e9,x1=-1e9,y1=-1e9;for(auto&q:o.p){x0=min(x0,q.first);x1=max(x1,q.first);y0=min(y0,q.second);y1=max(y1,q.second);}f32 R=o.r+grow;
 for(int y=max(0,(int)ceilf((y0-R)/G));y<=min(H-1,(int)floorf((y1+R)/G));y++)for(int x=max(0,(int)ceilf((x0-R)/G));x<=min(W-1,(int)floorf((x1+R)/G));x++){f32 px=x*G,py=y*G,d=1e9;int n=o.p.size();bool in=false;
  if(n==1)d=hypotf(px-o.p[0].first,py-o.p[0].second);else for(int i=0;i<(o.kind?n-1:n);i++){auto a=o.p[i],b=o.p[(i+1)%n];d=min(d,segd(px,py,a,b));if(!o.kind&&((a.second>py)!=(b.second>py))&&px<(b.first-a.first)*(py-a.second)/(b.second-a.second)+a.first)in=!in;}
  if(in||d<R+.003f){int&c=g[base+y*W+x],v=o.net<0?-1:o.net+1;if(c==0)c=v;else if(c!=v)c=-1;}}}
int main(int ac,char**av){string D=getenv("MZ")?getenv("MZ"):".";int seed=getenv("SEED")?atoi(getenv("SEED")):0;int no,nk;cin>>W>>H>>G>>nc>>VR;C.resize(nc);for(auto&c:C)cin>>c.w>>c.cl>>c.vr;cin>>no;vector<Ob>O(no);for(auto&o:O){int n;cin>>o.kind>>o.l>>o.net>>o.r>>o.cl>>n;o.p.resize(n);for(auto&q:o.p)cin>>q.first>>q.second;} // net -1 -> blocker for all, l = bitmask, l&8 blocks vias only-if set, l&16 no via block
 int nr;cin>>nr;vector<vector<char>>RG(nr,vector<char>((size_t)W*H,0));for(auto&m:RG){int np;cin>>np;while(np--){int n;cin>>n;vector<pair<f32,f32>>p(n);for(auto&q:p)cin>>q.first>>q.second;for(int y=0;y<H;y++)for(int x=0;x<W;x++){f32 px=x*G,py=y*G,d=1e9;bool in=false;for(int i=0;i<n;i++){auto a=p[i],b=p[(i+1)%n];if((a.second>py)!=(b.second>py)&&px<(b.first-a.first)*(py-a.second)/(b.second-a.second)+a.first)in=!in;}if(in){for(int i=0;i<n;i++)d=min(d,segd(px,py,p[i],p[(i+1)%n]));if(d>.33)m[y*W+x]=1;}}}}
 cin>>N;T.resize(N);for(auto&t:T){int k;cin>>t.cls>>t.rid>>t.plane>>k;t.terms.resize(k);for(auto&q:t.terms){int m;cin>>m;q.resize(m);for(int&v:q)cin>>v;}}
 size_t S=(size_t)W*H*NL;own.assign(nc,vector<int>(S,0));vown.assign(nc,vector<int>((size_t)W*H,0));
 #pragma omp parallel for
 for(int c=0;c<nc;c++){for(auto&o:O){for(int l=0;l<3;l++)if(o.l>>l&1)mark(own[c],l*H*W,o,C[c].w/2+max(C[c].cl,o.cl));if(!(o.l&16))mark(vown[c],0,o,C[c].vr+max(C[c].cl,o.cl));}}
 // congestion: per cell, count of nets whose copper (grown) covers; keep via hist & usage at cell resolution using disc stamps
 vector<unsigned short>us(S,0);vector<f32>hi(S,0);vector<vector<int>>path(N);vector<vector<pair<int,int>>>cells(N); // cells: stamped copper cells
 f32 clr=0;for(auto&c:C)clr=max(clr,c.cl);
 // A net of half width a occupies cells within a+clr/2; another centre line must sample its own disc -> approximate by occupying a+ (own half w + cl) of the narrowest, and test with class extra
 f32 base=C[0].w/2+C[0].cl;mt19937 rng(7);
 size_t S4=S+(size_t)W*H;vector<f32>g(S4);vector<int>from(S4);vector<int>st(S4,0);int stamp=0;
 auto disc=[&](f32 r){vector<pair<int,int>>v;int k=ceilf(r/G);for(int y=-k;y<=k;y++)for(int x=-k;x<=k;x++)if(hypotf(x,y)*G<r-1e-4)v.push_back({x,y});return v;};
 vector<vector<pair<int,int>>>dt(nc),dtx(nc);for(int c=0;c<nc;c++){f32 w=C[c].w,e=w>.6f?.011f:w>.45f?.017f:w>.3f?.011f:0.f;dt[c]=disc(w/2+base+e);} vector<vector<pair<int,int>>>dvc(nc),ringc(nc);for(int c=0;c<nc;c++){f32 v=C[c].vr;dvc[c]=disc(v+base+(v>.32f?.011f:v>.27f?.017f:.0006f));} // e: grid rounding, worked out exactly for these sizes
 for(int c=0;c<nc;c++)ringc[c]=disc(C[c].vr-C[0].w/2+.001); // extra cells to test for a via beyond thin centre line
 vector<vector<pair<int,int>>>rt(nc);for(int c=0;c<nc;c++)rt[c]=C[c].w>C[0].w+.01?disc(C[c].w/2-C[0].w/2+.001):vector<pair<int,int>>{{0,0}};
 auto rim=[&](vector<pair<int,int>>v){set<pair<int,int>>S0(v.begin(),v.end());vector<pair<int,int>>o;for(auto&q:v){bool e=q.first==0&&q.second==0;for(auto d:{pair<int,int>{1,0},{-1,0},{0,1},{0,-1}})if(!S0.count({q.first+d.first,q.second+d.second}))e=true;if(e)o.push_back(q);}return o;};for(auto&v:ringc)v=rim(v);for(auto&v:rt)v=rim(v);   // exact edge of the shape
 int iters=ac>1?atoi(av[1]):60;f32 pf=.6;vector<char>mark_(S,0);
 auto occupy=[&](int n,int s){for(auto&q:cells[n])us[q.first]+=s;};
 vector<int>ord(N);iota(ord.begin(),ord.end(),0);auto span=[&](int n){if(T[n].plane>=0)return 60;int a=1e9,b=-1,c=1e9,d=-1;for(auto&t:T[n].terms)for(int v:t){int q=v%(W*H);a=min(a,q%W);b=max(b,q%W);c=min(c,q/W);d=max(d,q/W);}return b-a+d-c;};
 stable_sort(ord.begin(),ord.end(),[&](int a,int b){return span(a)<span(b);});
 auto stampn=[&](int n){int c=T[n].cls;auto&all=path[n];auto&dv=dvc[c];auto&ringv=ringc[c];unordered_map<int,int>cs;for(size_t a=0;a<all.size();){int m=-all[a++];for(int e=0;e<m;e++){int i=all[a+e];int l=i/(W*H),x=i%W,y=(i/W)%H;if(l>2){l=all[a+e+1]/(W*H);}for(auto&d:dt[c]){int X=x+d.first,Y=y+d.second;if(X>=0&&Y>=0&&X<W&&Y<H)cs[id(l,X,Y)]|=0;}bool vi=e+1<m&&all[a+e+1]/(W*H)!=i/(W*H);if(vi)for(int L=0;L<3;L++)for(auto&d:dv){int X=x+d.first,Y=y+d.second;if(X>=0&&Y>=0&&X<W&&Y<H)cs[id(L,X,Y)]|=0;}
      for(auto&d:rt[c]){int X=x+d.first,Y=y+d.second;if(X>=0&&Y>=0&&X<W&&Y<H)cs[id(l,X,Y)]|=1;}if(vi)for(int L=0;L<3;L++)for(auto&d:ringv){int X=x+d.first,Y=y+d.second;if(X>=0&&Y>=0&&X<W&&Y<H)cs[id(L,X,Y)]|=1;}}a+=m;}
   cells[n].assign(cs.begin(),cs.end());};
 vector<char>fail(N,0);bool warm=false;{ifstream f((D+"/maze_state.txt"));int n,fl;size_t k;if(f){warm=true;while(f>>n>>fl>>k){path[n].resize(k);for(int&v:path[n])f>>v;fail[n]=fl||!k;int me=T[n].rid+1,cl=T[n].cls;for(size_t e=0;e<k;e++){int v=path[n][e];if(v<0)continue;int l=v/(W*H),xy=v%(W*H);if(l<3&&own[cl][v]&&own[cl][v]!=me)fail[n]=1;if(e+1<k&&path[n][e+1]>=0&&path[n][e+1]/(W*H)!=l&&vown[cl][xy]&&vown[cl][xy]!=me)fail[n]=1;}{vector<int>o;for(size_t e=0;e+1<k;e++)if(path[n][e]>=0&&path[n][e+1]>=0&&path[n][e]/(W*H)!=path[n][e+1]/(W*H))o.push_back(path[n][e]%(W*H));for(int a:o)for(int b:o)if(a!=b&&hypotf(a%W-b%W,a/W-b/W)*G<2*C[cl].vr)fail[n]=1;}if(fail[n]){path[n].clear();k=0;}if(k){stampn(n);occupy(n,1);}}ifstream h((D+"/maze_hist.bin"),ios::binary);h.read((char*)hi.data(),S*sizeof(f32));}}
 if(warm)pf=8;vector<int>best;int bestbad=1e9;vector<vector<int>>bp;
 auto t0=chrono::steady_clock::now();int lim=ac>2?atoi(av[2]):50;
 if(warm&&seed)pf=seed%2?4:12;for(int it=0;it<iters;it++){int bad=0,nf=0;if(seed){rng.seed(seed*1000+it);shuffle(ord.begin(),ord.end(),rng);}
  for(int n:ord){if(it>0||warm){bool cf=fail[n];if(!cf)for(auto&q:cells[n])if(us[q.first]>1&&q.second){cf=true;break;}if(!cf)continue;}
   occupy(n,-1);cells[n].clear();path[n].clear();fail[n]=0;int c=T[n].cls;auto&ow=own[c];auto&vo=vown[c];int me=T[n].rid+1;
   auto okc=[&](int i){int o=ow[i];return o==0||o==me;};auto&ringv=ringc[c];f32 vsep=2*C[c].vr+.005f;
   auto cost=[&](int i){f32 s=0;int l=i/(W*H),x=i%W,y=(i/W)%H;f32 m=0,h=0;for(auto&d:rt[c]){int X=x+d.first,Y=y+d.second;if(X<0||Y<0||X>=W||Y>=H)continue;int j=id(l,X,Y);m=max(m,(f32)us[j]);h=max(h,hi[j]);}return (1+h)*(1+m*pf*6)*(l==0?1.15f:l==1?.95f:1.f);};
   vector<vector<int>>terms=T[n].terms;vector<int>tree=terms[0];vector<char>done(terms.size(),0);done[0]=1;int pl=T[n].plane;int left=pl>=0?1:terms.size()-1;vector<int>all;
   unordered_map<int,int>tid;for(size_t k=1;k<terms.size();k++)for(int v:terms[k])tid[v]=k;
   vector<int>ov;while(left){stamp++;priority_queue<pair<f32,int>,vector<pair<f32,int>>,greater<>>q;int tx0=1e9,tx1=-1,ty0=1e9,ty1=-1;for(size_t k=1;k<terms.size();k++)if(!done[k])for(int v:terms[k]){int z=v%(W*H);tx0=min(tx0,z%W);tx1=max(tx1,z%W);ty0=min(ty0,z/W);ty1=max(ty1,z/W);}
    auto h=[&](int i){if(pl>=0)return 0.f;int x=i%W,y=(i/W)%H;int dx=max(0,max(tx0-x,x-tx1)),dy=max(0,max(ty0-y,y-ty1));return .95f*(max(dx,dy)+.414f*min(dx,dy));};
    for(int v:tree){g[v]=0;st[v]=stamp;from[v]=-1;q.push({h(v),v});}int hit=-1;
    while(!q.empty()){auto[f,i]=q.top();q.pop();if(f>g[i]+h(i)+1e-3)continue;if(i>=(int)S){hit=i;break;}auto z=tid.find(i);if(z!=tid.end()&&!done[z->second]){hit=i;break;}
     int l=i/(W*H),x=i%W,y=(i/W)%H;int pd=from[i]<0||from[i]/(W*H)!=l?-1:0,px=0,py=0;if(pd==0){px=x-from[i]%W;py=y-(from[i]/W)%H;}
     for(int dy=-1;dy<=1;dy++)for(int dx=-1;dx<=1;dx++){if(!dx&&!dy)continue;int X=x+dx,Y=y+dy;if(X<0||Y<0||X>=W||Y>=H)continue;int j=id(l,X,Y);if(!okc(j))continue;f32 b=0,lo=dx&&dy?1.343f:.95f;if(st[j]==stamp&&g[i]+lo>=g[j]-1e-4)continue;if(pd==0){int dt_=dx*px+dy*py;if(dx!=px||dy!=py)b=dt_>0?.3f:4.f;}f32 ng=g[i]+cost(j)*(dx&&dy?1.414f:1.f)+b;if(st[j]!=stamp||ng<g[j]-1e-4){g[j]=ng;st[j]=stamp;from[j]=i;q.push({ng+h(j),j});}}
     int xy=y*W+x,vv=vo[xy];bool nearown=false;for(int o:ov)if(o!=xy&&hypotf(o%W-x,o/W-y)*G<vsep)nearown=true;if(!nearown&&(vv==0||vv==me)&&!(pl<0&&[&]{for(int L=0;L<3;L++)if(L!=l){int j=id(L,x,y);if(st[j]!=stamp||g[i]+14<g[j])return false;}return true;}())){f32 m=0,hh=0;for(int L=0;L<3;L++)for(auto&d:ringv){int X=x+d.first,Y=y+d.second;if(X<0||Y<0||X>=W||Y>=H)continue;int j=id(L,X,Y);m=max(m,(f32)us[j]);hh=max(hh,hi[j]);}f32 vc=14*(1+hh)*(1+m*pf*6);
      if(pl>=0&&RG[pl][xy]){int j=id(3,x,y);f32 ng=g[i]+vc;if(st[j]!=stamp||ng<g[j]-1e-4){g[j]=ng;st[j]=stamp;from[j]=i;q.push({ng,j});}}
      for(int L=0;L<3;L++)if(L!=l){int j=id(L,x,y);if(ow[j]==-1||(ow[j]&&ow[j]!=me))continue;f32 ng=g[i]+vc;if(st[j]!=stamp||ng<g[j]-1e-4){g[j]=ng;st[j]=stamp;from[j]=i;q.push({ng+h(j),j});}}}}
    if(hit<0){fail[n]=1;if(it==0){fprintf(stderr,"FAIL %d",n);for(size_t k=1;k<terms.size();k++)if(!done[k])fprintf(stderr," %d",(int)k);fprintf(stderr,"\n");}break;}left--;if(pl<0){int k=tid[hit];done[k]=1;for(int v:terms[k])tree.push_back(v);}vector<int>p;for(int i=hit;i>=0;i=from[i])p.push_back(i);for(int v:p){tree.push_back(v);}for(size_t e=0;e+1<p.size();e++)if(p[e]/(W*H)!=p[e+1]/(W*H))ov.push_back(p[e]%(W*H));all.push_back(-(int)p.size());for(int v:p)all.push_back(v);}
   path[n]=all;stampn(n);occupy(n,1);nf+=fail[n];}
  nf=0;for(int n=0;n<N;n++){bool cf=fail[n];nf+=fail[n];for(auto&q:cells[n])if(q.second&&us[q.first]>1){cf=true;hi[q.first]+=.4f;}bad+=cf;}
  double el=chrono::duration<double>(chrono::steady_clock::now()-t0).count();fprintf(stderr,"iter %d conflicting nets %d (no path %d) %.1fs\n",it,bad,nf,el);if(bad<bestbad){bestbad=bad;bp=path;}if(!bad||el>lim)break;pf=min(pf*1.35f,40.f);}
 for(int n=0;n<N;n++)for(auto&q:cells[n])if(q.second&&us[q.first]>1){int l=q.first/(W*H),x=q.first%W,y=(q.first/W)%H;fprintf(stderr,"CLASH %d %d %.1f %.1f\n",n,l,x*G,y*G);break;}
 {ofstream h((D+"/maze_hist.bin"),ios::binary);h.write((char*)hi.data(),S*sizeof(f32));}
 for(int n=0;n<N;n++){cout<<n<<" "<<(int)fail[n]<<" "<<bp[n].size();for(int v:bp[n])cout<<" "<<v;cout<<"\n";}}
