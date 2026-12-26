// Simulated annealing of small parts: half-perimeter wire length + pad anchors + courtyard overlap. Input format: see place.py run().
#include <bits/stdc++.h>
using namespace std; typedef double D;
struct Part{D x0,y0,x1,y1,u,v;int a,s;D r0,r1,r2,r3;}; struct Pad{int p;D x,y;}; struct Net{D w;vector<int> q;}; struct An{int a,b;D w;}; struct R{D a,b,c,d;};
int nm,na,np,nn,nk,seed;long it;vector<Part>P;vector<Pad>Q;vector<Net>T;vector<An>K;vector<R>O;vector<vector<int>>pn,pk;vector<R>B;
static inline void rt(D x,D y,int a,D&X,D&Y){switch(a){case 0:X=x;Y=y;break;case 1:X=y;Y=-x;break;case 2:X=-x;Y=-y;break;default:X=-y;Y=x;}}
static inline void pos(const Pad&q,D&X,D&Y){const Part&p=P[q.p];rt(q.x,q.y,p.a,X,Y);X=p.u+(p.s?-X:X);Y+=p.v;}
R box(const Part&p){D a,b,c,d;rt(p.x0,p.y0,p.a,a,b);rt(p.x1,p.y1,p.a,c,d);if(p.s){a=-a;c=-c;}return{p.u+min(a,c),p.v+min(b,d),p.u+max(a,c),p.v+max(b,d)};}
static inline D ov(const R&a,const R&b){D w=min(a.c,b.c)-max(a.a,b.a),h=min(a.d,b.d)-max(a.b,b.b);return w>0&&h>0?w*h+.3*min(w,h):0;}
D netc(int n){D a=1e9,b=-1e9,c=1e9,d=-1e9,X,Y;for(int i:T[n].q){pos(Q[i],X,Y);a=min(a,X);b=max(b,X);c=min(c,Y);d=max(d,Y);}return T[n].w*(b-a+d-c);}
D ank(int k){D X,Y,U,V;pos(Q[K[k].a],X,Y);pos(Q[K[k].b],U,V);return K[k].w*(fabs(X-U)+fabs(Y-V));}
D over(int i,int skip=-1){D s=0;const R&b=B[i];for(int j=0;j<nm;j++)if(j!=i&&j!=skip)s+=ov(b,B[j]);for(auto&o:O)s+=ov(b,o);const Part&p=P[i];s+=3*(max(0.,p.r0-b.a)+max(0.,p.r1-b.b)+max(0.,b.c-p.r2)+max(0.,b.d-p.r3));return s;}
int main(){cin>>nm>>na>>np>>nn>>nk>>seed>>it;P.resize(na);for(auto&p:P){D a;cin>>p.x0>>p.y0>>p.x1>>p.y1>>p.u>>p.v>>a>>p.s>>p.r0>>p.r1>>p.r2>>p.r3;p.a=((int)a/90)%4;}
 Q.resize(np);for(auto&q:Q)cin>>q.p>>q.x>>q.y;T.resize(nn);pn.resize(na);pk.resize(na);for(int i=0;i<nn;i++){int c;cin>>T[i].w>>c;T[i].q.resize(c);set<int>s;for(int&q:T[i].q){cin>>q;s.insert(Q[q].p);}for(int p:s)pn[p].push_back(i);}
 K.resize(nk);for(int i=0;i<nk;i++){cin>>K[i].a>>K[i].b>>K[i].w;pk[Q[K[i].a].p].push_back(i);if(Q[K[i].b].p!=Q[K[i].a].p)pk[Q[K[i].b].p].push_back(i);}
 int no;cin>>no;O.resize(no);for(auto&o:O)cin>>o.a>>o.b>>o.c>>o.d;
 mt19937_64 g(seed*7919+13);uniform_real_distribution<D>U(0,1);normal_distribution<D>G(0,1);B.resize(nm);
 for(int i=0;i<nm;i++){auto&p=P[i];p.u=p.r0+U(g)*(p.r2-p.r0);p.v=p.r1+U(g)*(p.r3-p.r1);p.a=g()%4;B[i]=box(p);}
 vector<D>nc(nn),kc(nk);for(int i=0;i<nn;i++)nc[i]=netc(i);for(int i=0;i<nk;i++)kc[i]=ank(i);vector<D>nn2(nn),kk2(nk);
 for(long t=0;t<it;t++){D f=(D)t/it,Te=8*pow(.004,f)*1.0,lam=2+60*f*f*f+(f>.9?400*(f-.9)*10:0),sg=max(.12,20*pow(1-f,2.2));
  int i=g()%nm,j=-1;Part si=P[i],sj;R bi=B[i],bj;D o0=over(i),o1;D r=U(g);
  if(r<.18){j=g()%nm;if(j==i)continue;sj=P[j];bj=B[j];o0+=over(j,i);swap(P[i].u,P[j].u);swap(P[i].v,P[j].v);}
  else if(r<.36)P[i].a=(P[i].a+1+g()%3)%4;else if(r<.44&&!pk[i].empty()){int k=pk[i][g()%pk[i].size()],oq=Q[K[k].a].p==i?K[k].b:K[k].a;D X,Y;pos(Q[oq],X,Y);P[i].u=X+G(g)*2;P[i].v=Y+G(g)*2;}
  else{P[i].u+=G(g)*sg;P[i].v+=G(g)*sg;}
  for(Part*p:{&P[i],j>=0?&P[j]:&P[i]}){p->u=min(max(p->u,p->r0),p->r2);p->v=min(max(p->v,p->r1),p->r3);p->u=round(p->u*20)/20;p->v=round(p->v*20)/20;}
  B[i]=box(P[i]);if(j>=0)B[j]=box(P[j]);o1=over(i)+(j>=0?over(j,i):0);D d=lam*(o1-o0);
  static vector<int>tn,tk;tn=pn[i];tk=pk[i];if(j>=0){for(int n:pn[j])if(find(tn.begin(),tn.end(),n)==tn.end())tn.push_back(n);for(int n:pk[j])if(find(tk.begin(),tk.end(),n)==tk.end())tk.push_back(n);}
  for(int n:tn){nn2[n]=netc(n);d+=nn2[n]-nc[n];}for(int k:tk){kk2[k]=ank(k);d+=kk2[k]-kc[k];}
  if(d<=0||U(g)<exp(-d/Te)){for(int n:tn)nc[n]=nn2[n];for(int k:tk)kc[k]=kk2[k];}else{P[i]=si;B[i]=bi;if(j>=0){P[j]=sj;B[j]=bj;}}}
 D c=0,o=0;for(D x:nc)c+=x;for(D x:kc)c+=x;for(int i=0;i<nm;i++){o+=over(i);}printf("%f %f\n",c,o);for(int i=0;i<nm;i++)printf("%.2f %.2f %d\n",P[i].u,P[i].v,P[i].a*90);}
