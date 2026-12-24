// Forward IDA* oracle for robot path planning on trees. C++17. No dependence on the counting DP.
// ./ida [--trace] [--nodes N] [--states N] [--depth D] [--edges strict|union|mutual]
// stdout: distance or No solution! (exit 0), UNKNOWN (exit 2). Invalid input: exit 1.
#include <bits/stdc++.h>
using namespace std;

namespace oracle {
struct Instance {
    int n,s,t;
    vector<vector<int>> adj;
    string start; // '.' empty, 'B' blocking object, 'R' robot
};
Instance read(istream& in,const string& policy="strict"){
    Instance a;
    if(!(in>>a.n>>a.s>>a.t)||a.n<1||a.n>1000||
       min(a.s,a.t)<0||max(a.s,a.t)>=a.n)throw runtime_error("bad header");
    int n=a.n;
    vector<vector<bool>> e(n,vector<bool>(n));
    a.adj.resize(n);
    for(int i=0;i<n;++i){
        int h,k;
        if(!(in>>h>>k)||h<0||h>1||k<0||k>n)throw runtime_error("bad row");
        a.start+=h?'.':'B';
        for(int j=0,v;j<k;++j){
            if(!(in>>v)||v<0||v>=n||v==i)throw runtime_error("bad neighbor");
            e[i][v]=true;
        }
    }
    if(a.start[a.s]=='B')throw runtime_error("obstacle at start");
    a.start[a.s]='R';
    if(policy!="strict"&&policy!="mutual"&&policy!="union")throw runtime_error("bad edge policy");
    for(int i=0;i<n;i++)for(int j=0;j<i;j++){
        if(policy=="strict"&&e[i][j]!=e[j][i])throw runtime_error("asymmetric edge; specify --edges union or mutual");
        if(policy=="mutual" ? (e[i][j]&&e[j][i]) : (e[i][j]||e[j][i])){
            a.adj[i].push_back(j);a.adj[j].push_back(i);
        }
    }
    return a;
}
struct Move{int u,v;};
struct Limits{
    long long nodes=5000000,states=0; // 0 = unlimited
    int depth=INT_MAX;
};
struct Answer {
    int distance=-2; // -2 UNKNOWN, -1 proved impossible
    long long expanded=0;
    int limit=0;
    vector<Move> path;
};
struct IDA {
    const Instance& a;
    vector<int> dist,par,tin,tout;
    bool tree;
    explicit IDA(const Instance& input):a(input),dist(a.n,-1),par(a.n,-1),tin(a.n),tout(a.n){
        vector<int> q{a.t};dist[a.t]=0;
        int deg=0;
        for(size_t i=0;i<q.size();i++){
            int u=q[i];deg+=a.adj[u].size();
            for(int v:a.adj[u])if(dist[v]<0)
                dist[v]=dist[u]+1,par[v]=u,q.push_back(v);
        }
        tree=deg==2*((int)q.size()-1);
        if(tree){
            int timer=0;
            auto visit=[&](auto&& self,int u)->void{
                tin[u]=timer++;
                for(int v:a.adj[u])if(par[v]==u)self(self,v);
                tout[u]=timer;
            };
            visit(visit,a.t);
        }
    }
    // In a tree the robot has to visit every vertex on r..t.
    // Every blocking object now on that path must move at least once.
    bool onPath(int u,int r)const{
        return tree&&tin[u]<=tin[r]&&tin[r]<tout[u];
    }
    struct Frame {
        int r,blocked;
        Move in;
        int phase=0,u=0,k=0;
        // Generate robot toward t, path-clearing obstacles, robot away,
        // other obstacles. No legal move is discarded by this ordering.
        bool next(const Instance& a,const IDA& engine,const string& board,Move& out){
            while(phase<4){
                bool robot=(phase%2==0);
                int end=robot?1:a.n;
                for(;u<end;++u,k=0){
                    int x=robot?r:u;
                    if(!robot&&(board[x]!='B'||engine.dist[x]<0))continue;
                    for(;k<(int)a.adj[x].size();){
                        int v=a.adj[x][k++];
                        if(board[v]!='.'||(x==in.v&&v==in.u))continue;
                        bool good=robot?engine.dist[v]<engine.dist[x]:
                                  engine.onPath(x,r)&&!engine.onPath(v,r);
                        if(good==(phase<2)){out={x,v};return true;}
                    }
                }
                ++phase;u=k=0;
            }
            return false;
        }
    };
    Answer run(Limits cap={})const{
        Answer res;
        if(a.s==a.t){res.distance=0;return res;}
        if(dist[a.s]<0){res.distance=-1;return res;}
        int initial=0;
        for(int u=0;u<a.n;u++)if(a.start[u]=='B'&&onPath(u,a.s))++initial;
        // Full board equality, including the robot. Hash collisions are harmless.
        unordered_map<string,int> best;
        string board=a.start;
        for(int limit=dist[a.s]+initial;;){
            res.limit=limit;
            if(limit>cap.depth)return res;
            best.clear();
            int nextLimit=INT_MAX;
            size_t boundary=0; // discovered, but never expanded in this iteration
            vector<Frame> st{{a.s,initial,{-1,-1}}};
            best.emplace(board,0);++res.expanded;
            while(!st.empty()){
                Frame& p=st.back();Move mv;
                if(!p.next(a,*this,board,mv)){
                    if(p.in.u>=0)swap(board[p.in.u],board[p.in.v]);
                    st.pop_back();continue;
                }
                auto [u,v]=mv;
                int r=p.r,b=p.blocked,g=(int)st.size();
                // Across a robot move on a tree, the path changes by one
                // obstacle-free vertex. Only an obstacle move changes b.
                if(u==r)r=v;
                else b+=int(onPath(v,r))-int(onPath(u,r));
                swap(board[u],board[v]);
                auto it=best.find(board);
                if(it!=best.end()&&it->second<=g){
                    swap(board[u],board[v]);continue;
                }
                int score=g+dist[r]+b;
                if(score>limit){
                    // Remember new cutoff states. A shorter route may still
                    // expand them within this very contour.
                    if(it==best.end()){
                        if(cap.states&&(long long)best.size()>=cap.states)return res;
                        best.emplace(board,INT_MAX);++boundary;
                    }
                    nextLimit=min(nextLimit,score);
                    swap(board[u],board[v]);continue;
                }
                if(r==a.t){
                    res.distance=g;
                    for(size_t k=1;k<st.size();k++)res.path.push_back(st[k].in);
                    res.path.push_back(mv);
                    return res;
                }
                if((cap.nodes&&res.expanded>=cap.nodes)||
                   (cap.states&&it==best.end()&&(long long)best.size()>=cap.states))return res;
                if(it==best.end())best.emplace(board,g);
                else{
                    if(it->second==INT_MAX)--boundary;
                    it->second=g;
                }
                ++res.expanded;
                st.push_back({r,b,mv});
            }
            // An empty boundary proves closure of the reachable set.
            if(!boundary){res.distance=-1;return res;}
            if(cap.nodes&&res.expanded>=cap.nodes)return res;
            limit=nextLimit;
        }
    }
};
bool replay(const Instance& a,const Answer& ans,ostream* out=nullptr){
    if(ans.distance<0||ans.distance!=(int)ans.path.size())return false;
    string board=a.start;
    for(auto [u,v]:ans.path){
        if(u<0||u>=a.n||v<0||v>=a.n||board[u]=='.'||board[v]!='.'||
           find(a.adj[u].begin(),a.adj[u].end(),v)==a.adj[u].end())return false;
        if(out)*out<<board[u]<<' '<<u<<' '<<v<<'\n';
        swap(board[u],board[v]);
    }
    return board[a.t]=='R';
}
}
#ifndef IDA_LIBRARY
int main(int argc,char**argv){
    using namespace oracle;
    try{
        Limits cap;bool trace=false,autoStates=true;string policy="strict";
        for(int i=1;i<argc;i++){
            string key=argv[i];
            if(key=="--trace"){trace=true;continue;}
            if(++i>=argc)throw runtime_error("missing argument");
            if(key=="--edges"){policy=argv[i];continue;}
            long long x=stoll(argv[i]);
            if(x<0)throw runtime_error("negative limit");
            if(key=="--nodes")cap.nodes=x;
            else if(key=="--states")cap.states=x,autoStates=false;
            else if(key=="--depth"&&x<=INT_MAX)cap.depth=(int)x;
            else throw runtime_error("bad argument: "+key);
        }
        auto a=read(cin,policy);
        if(autoStates)cap.states=64000000/(a.n+100);
        auto ans=IDA(a).run(cap);
        if(trace||ans.distance==-2)cerr<<"expanded "<<ans.expanded<<" threshold "<<ans.limit<<"\n";
        if(ans.distance==-2){cout<<"UNKNOWN\n";return 2;}
        if(ans.distance==-1)cout<<"No solution!\n";
        else{
            if(!replay(a,ans,trace?&cerr:nullptr))throw runtime_error("replay failed");
            cout<<ans.distance<<'\n';
        }
    }catch(const exception& e){cerr<<e.what()<<'\n';return 1;}
}
#endif
