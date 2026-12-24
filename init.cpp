#define TEST
#include "solver.cpp"
namespace refdp {
#include "reference.cpp"
}
int main(){
    mt19937 rng(42592);
    for(int k=1;k<=20000;++k){
        Solver a;int n=a.n=5+rng()%68;a.s=0;a.t=n-1;a.a.resize(n);a.occ.resize(n);
        int d=1+rng()%(n-1);
        for(int i=1;i<n;i++){
            int p=i>=n-d?(i==n-d?0:i-1):(rng()%4==0?0:(int)rng()%i);
            p=abs(p);a.a[p].push_back(i);a.a[i].push_back(p);a.occ[i]=rng()%2;
        }
        refdp::Solver b;b.s=a.s;b.t=a.t;b.a=a.a;b.occ=a.occ;b.n=n;
        a.prepare();b.prepare();
        for(int type=0;type<2;type++){
            auto old=b.init(type);
            if(!type){auto u=b.init(2);old.insert(u.begin(),u.end());}
            for(auto [f,h,c,w]:a.initial(type)){
                auto it=old.find({f,h,c});
                if(it==old.end()||it->second!=w){cerr<<k<<" at "<<f<<" "<<h<<" "<<c<<": "<<w<<" vs "<<(it==old.end()?-1:it->second)<<endl;return 1;}
                old.erase(it);
            }
            if(!old.empty()){cerr<<k<<" missing "<<old.size()<<"\n";return 1;}
        }
    }
    cerr<<"20000 tables OK\n";
}
