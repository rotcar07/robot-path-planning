// Explicit DP used only in tests. Include inside namespace refdp.
#include <bits/stdc++.h>
using namespace std;

const int INF=100000000;
// Cut on the main path: fresh holes owed, available holes, delayed holes.
struct State{int f,h,c;bool operator<(const State&o)const{return tie(f,h,c)<tie(o.f,o.h,o.c);}};
using Table=map<State,int>;
void relax(Table &t,int f,int h,int c,int cost){
    auto [it,b]=t.emplace(State{f,h,c},cost);if(!b)it->second=min(cost,it->second);
}
vector<int> pref(vector<int> v){
    sort(v.begin(),v.end()); vector<int> p{0};
    for(int x:v)p.push_back(p.back()+x);
    return p;
}
struct Solver{
    int n,s,t,d;vector<vector<int>> a;
    vector<int> occ,path,side,suf,dem;
    vector<vector<int>> supply;
    void holes(int x,int p,int dep,vector<int>&v){
        if(!occ[x])v.push_back(dep);
        for(int y:a[x])if(y!=p)holes(y,x,dep+1,v);
    }
    void prepare(){
        vector<int> pa(n,-1),q{s};pa[s]=s;
        for(int i=0;i<(int)q.size();++i)for(int y:a[q[i]])if(pa[y]<0)pa[y]=q[i],q.push_back(y);
        path.clear();for(int x=t;x!=s;x=pa[x])path.push_back(x);
        path.push_back(s);reverse(path.begin(),path.end());d=path.size()-1;
        supply.assign(d+1,{});side.assign(d+1,0);suf.assign(d+1,0);dem.assign(d+1,0);
        for(int i=d;i>=1;--i){
            int x=path[i];if(!occ[x])supply[i].push_back(0);
            for(int y:a[x])if(y!=path[i-1]&&(i==d||y!=path[i+1])){
                if(i<d)side[i]=1;
                holes(y,x,1,supply[i]);
            }
            sort(supply[i].begin(),supply[i].end());
            suf[i-1]=suf[i]+supply[i].size();dem[i-1]=dem[i]+1+side[i];
        }
    }
    // 0: standard retreats, 1: initially visit v1, 2: borrow a forward hole.
    Table init(int type=0){
        Table dp;
        vector<int> back{0};for(int y:a[s])if(y!=path[1])holes(y,s,1,back);
        auto p=pref(back);
        if(type){
            if(a[s].size()<3)return dp;
            for(int h=1;h<(int)back.size()&&h<=dem[0];h++)for(int c=0;c+h<=dem[0];c++){
                int u=max(0,c-1),L=h+max(1,u);
                if(type==1&&L<(int)back.size())
                    relax(dp,0,h,c,4+p[L+1]-(u==0)+2);
                if(type==2&&h+max(0,u-1)<(int)back.size())
                    relax(dp,1,h,c,4+p[h+max(0,u-1)+1]+1+(u>0));
            }
            return dp;
        }
        for(int c=0;c<(int)p.size()&&c<=dem[0];++c)relax(dp,0,0,c,p[c]);
        backup(dp,s,path[1],0,0,{});
        if(a[s].size()>=3)for(int v:a[s])if(v!=path[1]){
            vector<int> other;
            for(int y:a[s])if(y!=path[1]&&y!=v)holes(y,s,1,other);
            backup(dp,v,s,1,occ[v],other);
        }
        return dp;
    }
    void backup(Table&dp,int q,int par,int l,int m,vector<int> other){
        auto extra=pref(other);
        int clear=0;
        while(a[q].size()==2){
            int x=a[q][0]^a[q][1]^par;par=q;q=x;++l;
            clear+=m;m+=occ[q];
        }
        if(a[q].size()<3)return;
        vector<vector<int>> groups;vector<int> all;
        for(int y:a[q])if(y!=par){
            vector<int> v;holes(y,q,1,v);if(v.empty())continue;
            groups.push_back(v);all.insert(all.end(),v.begin(),v.end());
        }
        sort(all.begin(),all.end());auto sum=pref(all);int H=all.size();
        // best[L][h]: extra cost to reserve a parking spot and export h holes.
        vector<vector<int>> best(H+1,vector<int>(H+1,l?2:INF));
        for(auto &v:groups){
            sort(v.begin(),v.end()); vector<int> w;
            set_difference(all.begin(),all.end(),v.begin(),v.end(),back_inserter(w));
            auto f=pref(v),g=pref(w);
            for(int L=1;L<=H;L++){
                int x=max(1,L-(int)w.size());
                while(x<(int)v.size()&&x<L&&v[x]<w[L-x-1])++x;
                if(!l&&w.size()&&L>=2){
                    int b=min(x,L-1);int val=f[b]+g[L-b]-sum[L]+2;
                    for(int h=1;h<L;h++)best[L][h]=min(best[L][h],val);
                }
                for(int h=1;h<L&&h<=(int)w.size();++h){
                    int b=min(x,L-h);
                    best[L][h]=min(best[L][h],f[b]+g[L-b]-sum[L]);
                }
            }
        }
        if(l&&a[s].size()>=3&&m+1<H) {
            // Export one hole to a second branch at s, then use the freed
            // stem and the remaining holes. Optimize both sets jointly.
            for(int taken=1;taken<=l+H-m-1;taken++){
                int u=max(0,taken-l),L=m+1+max(1,u);
                if(L>H)break;
                int r=min(l,taken);
                int base=2*(l+1)+clear+l+sum[L]-(u==0)+best[L][1]+1+2
                         +r*(r+1)/2+u*l;
                for(int h=1;h<=taken&&h<=dem[0];h++){
                    for(int c=max(0,taken-h);c<=taken-h+2&&c+h<=dem[0];c++){
                        if(taken-h!=max(0,c-2))continue;
                        relax(dp,0,h,c,base+(c>=2));
                    }
                }
            }
        }
        for(int h=1;h+m<H&&h<=dem[0];h++)
            for(int c=0;c+h<=dem[0];c++){
                int r=min(c,l+1),u=c-r,L=m+h+max(1,u);
                if(L>H)break;
                int cost=2*(l+1)+clear+h*l+r*(r-1)/2+u*l+sum[L]-(u==0)+best[L][h];
                if(cost<INF)for(int j=0;j<(int)extra.size()&&h+c+j<=dem[0];j++)
                    relax(dp,0,h,c+j,cost+extra[j]);
            }
    }
    // Reference DP over explicit triples, only used by compare.cpp.
    int slow(){
        if(s==t)return 0;
        prepare();
        return min({run(0),run(1),run(2)});
    }
    int run(int type){
        Table dp=init(type);
        for(int i=1;i<=d;i++){
            Table nx;
            // 0: no sidestep. 1: pay through the path vertex.
            // 2: feed the sidestep directly from its own hanging subtree.
            for(int mode=0;mode<=2;mode++){
                if(mode&&!side[i])continue;
                auto v=supply[i];int base=mode?3:0;
                if(mode==2){auto it=upper_bound(v.begin(),v.end(),0);if(it==v.end())continue;base=*it+1;v.erase(it);}
                auto p=pref(v);
                for(auto [st,cost]:dp){
                    auto [f,h,c]=st;int w=cost+f+h+c+base;
                    int need=1+(mode==1),use=min(h,need-(type==1&&i==1));f+=need-use;h-=use;
                    if(mode)h+=c,c=0;
                    for(int k=0;k<(int)p.size();k++){
                        int F=max(0,f-k),H=h+max(0,k-f);
                        if(F>suf[i]||H+c>dem[i])continue;
                        for(int z=(!mode&&c>0);z<=1+(mode!=0);z++)if(H+c+z<=dem[i])
                            relax(nx,F,H,c+z,w+p[k]+(z==2));
                    }
                }
            }
            dp.swap(nx);
        }
        return dp.empty()?INF:dp.begin()->second+d;
    }
};
