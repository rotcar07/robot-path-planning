// Check the compression independently, starting just before a fork.
// Inputs are artificial DP frontiers. The reference stores every triple.
#define TEST
#include "solver.cpp"
using T = map<array<int,3>,int>;
int full(Solver& s,List start){
    T table;
    auto put=[](T &a,int f,int h,int c,int w){
        auto [it,added]=a.emplace(array<int,3>{f,h,c},w);
        if(!added)it->second=min(it->second,w);
    };
    for(auto x:start)put(table,x.f,x.h,x.c,x.cost);
    for(int i=1;i<=s.d;i++){
        T next;
        for(int m=0;m<=(s.side[i]?2:0);m++){
            Vec a=s.supply[i];int extra=m?3:0;
            if(m==2){
                auto v=upper_bound(a.begin(),a.end(),0);
                if(v==a.end())continue;
                extra=*v+1;a.erase(v);
            }
            Vec p=prefix(a);
            for(auto [key,w]:table){
                auto [f,h,c]=key;
                int fee=w+f+h+c+extra,need=1+(m==1),use=min(need,h);
                f+=need-use;h-=use;
                if(m){h+=c;c=0;}
                for(int k=0;k<(int)p.size();k++){
                    int F=max(f-k,0),H=h+max(k-f,0);
                    if(F>s.suf[i])continue;
                    for(int z=(c>0);z<=1+(m>0);z++)if(H+c+z<=s.dem[i])
                        put(next,F,H,c+z,fee+p[k]+(z==2));
                }
            }
        }
        table.swap(next);
    }
    return table.empty()?INF:table.begin()->second;
}
int main(){
    mt19937 gen(23657);int solved=0;
    for(int rep=0;rep<5000;rep++){
        Solver s;s.n=160;s.d=6+gen()%13;
        int d=s.d;
        s.side.assign(d+2,0);s.supply.resize(d+1);s.dem.assign(d+1,0);
        s.suf.assign(d+1,0);s.lower.assign(d+1,Vec(s.n+1,0));
        for(int i=d;i>=1;i--){
            s.side[i]=i==1||(i<d&&(gen()%100<30));
            if(gen()%2)s.supply[i].push_back(0);
            if(s.side[i]||i==d){
                int k=gen()%6;
                while(k--)s.supply[i].push_back(1+gen()%6);
                sort(s.supply[i].begin(),s.supply[i].end());
            }
            s.suf[i-1]=s.suf[i]+s.supply[i].size();
            s.dem[i-1]=s.dem[i]+1+s.side[i];
        }
        List start;
        for(int i=0;i<50;i++){
            int g=2+gen()%(d-1),h=2+gen()%(g-1),f=2+gen()%6;
            start.push_back({f,h,g-h,int(gen()%20)});
        }
        int ref=full(s,start),got=s.solve(start,false,0);
        if(ref!=got){cerr<<"failure "<<rep<<" "<<ref<<" "<<got<<endl;return 1;}
        solved+=got<INF;
    }
    cerr<<"5000 frontiers OK, "<<solved<<" finite\n";
}
