#define TEST
#include "solver.cpp"
namespace refdp {
#include "reference.cpp"
}
mt19937 rng(83413);
int main(int argc,char**argv){
  if(argc!=2)return 2;
  for(int rep=1;rep<=atoi(argv[1]);rep++){
    Solver z; int n=z.n=10+rng()%23;z.a.resize(n);z.occ.resize(n);int d=n*(3+rng()%6)/10;
    for(int i=1;i<n;++i){
       int p=i<=d?i-1:rng()%i;
       z.a[i].push_back(p);z.a[p].push_back(i);
    }
    z.s=0;z.t=d;if(rep%3==0)z.s=rng()%d;
    int b=rng()%91+5;
    for(int i=0;i<n;i++)z.occ[i]=(i!=z.s&&int(rng()%100)<b);
    refdp::Solver a; a.n=n;a.s=z.s;a.t=z.t;a.a=z.a;a.occ=z.occ;int x=a.slow(),y=z.fast(false),w=z.fast();
    if(x!=y||y!=w){
      cerr<<rep<<" slow="<<x<<" fast="<<y<<" pruned="<<w<<endl;
      cout<<n<<" "<<z.s<<" "<<z.t<<"\n";
      for(int i=0;i<n;i++){cout<<1-z.occ[i]<<" "<<z.a[i].size();for(int v:z.a[i])cout<<" "<<v;cout<<'\n';}return 1;
    }
    if(rep%1000==0)cerr<<rep<<" OK\n";
  }
}
