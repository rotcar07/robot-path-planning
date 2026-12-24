// g++ -std=c++17 -O2 duel.cpp -o duel
// ./duel random 10000 12345 12 200000
// python3 trees.py 7 | ./duel all
// ./duel one < sample.in
#define IDA_LIBRARY
#define TEST
#include "ida.cpp"
#include "solver.cpp"
using namespace oracle;
long long total,solved,impossible,unknown;
long long budget=200000;
void printInput(const Instance&a,ostream&o){
    o<<a.n<<" "<<a.s<<" "<<a.t<<"\n";
    for(int i=0;i<a.n;i++){
        o<<(a.start[i]!='B')<<" "<<a.adj[i].size();
        for(int v:a.adj[i])o<<" "<<v;
        o<<"\n";
    }
}
void test(const Instance&a,int bfs=-3,bool one=false){
    ++total;
    IDA id(a);
    if(!id.tree||id.dist[a.s]<0)throw runtime_error("expected connected tree");
    Answer r=id.run({budget,64000000/(100+a.n),INT_MAX});
    Solver z;z.a=a.adj;z.s=a.s;z.t=a.t;z.n=a.n;
    for(char c:a.start)z.occ.push_back(c=='B');
    auto dp=[&](bool pre){int v=z.fast(pre);return v>=INF?-1:v;};
    int x=dp(false),y=dp(true);
    if(one)cerr<<"IDA* "<<r.distance<<" DP "<<x<<" DP+bound "<<y<<" nodes "<<r.expanded<<"\n";
    bool ok=r.distance<0||replay(a,r,one?&cerr:nullptr);
    if(!ok||x!=y||(r.distance!=-2&&r.distance!=x)||(bfs!=-3&&bfs!=x)){
        cerr<<"Mismatch at "<<total<<" IDA*="<<r.distance<<" DP="<<x<<" DP+bound="<<y<<" BFS="<<bfs<<"\n";
        printInput(a,cout);
        if(r.distance>=0)replay(a,r,&cerr);
        exit(1);
    }
    if(r.distance==-2)unknown++;
    else if(r.distance==-1)impossible++;
    else solved++;
}
void edge(Instance& a,int i,int j){a.adj[i].push_back(j);a.adj[j].push_back(i);}
void exhaustive(){
    int n;
    while(cin>>n){
        if(n<2||n>12)throw runtime_error("tree size outside exhaustive range");
        Instance a{n,0,0,vector<Vec>(n),string(n,'.')};
        for(int i=1,p;i<n;i++){cin>>p;edge(a,i,p);}
        int N=1<<n;
        for(int t=0;t<n;t++){
            a.t=t;
            Vec dis(n*N,-1),q;
            auto add=[&](int r,int m,int d){int k=r*N+m;if(dis[k]<0)dis[k]=d,q.push_back(k);};
            for(int m=0;m<N;m++)if(!(m>>t&1))add(t,m,0);
            for(size_t j=0;j<q.size();j++){
                int r=q[j]/N,m=q[j]%N;
                for(int u=0;u<n;u++)if(u==r||(m>>u&1))
                    for(int v:a.adj[u])if(v!=r&&!(m>>v&1)){
                        if(u==r)add(v,m,dis[q[j]]+1);
                        else add(r,m^(1<<u)^(1<<v),dis[q[j]]+1);
                    }
            }
            for(int r=0;r<n;r++)if(r!=t)for(int m=0;m<N;m++)if(!(m>>r&1)){
                a.s=r;
                for(int u=0;u<n;u++)a.start[u]=u==r?'R':(m>>u&1)?'B':'.';
                test(a,dis[r*N+m]);
            }
        }
    }
}
int main(int argc,char**argv){
    string mode=argc>1?argv[1]:"random";
    if(mode=="one"){
        if(argc>2)budget=stoll(argv[2]);
        test(oracle::read(cin),-3,true);
    }else if(mode=="all"){if(argc>2)budget=stoll(argv[2]);exhaustive();}
    else if(mode=="random"){
        int count=argc>2?stoi(argv[2]):10000;
        mt19937 rng(argc>3?stoul(argv[3]):12345);
        int top=argc>4?stoi(argv[4]):12;
        if(argc>5)budget=stoll(argv[5]);
        if(top<2||top>1000||budget<0)return 3;
        for(int i=0;i<count;i++){
            int n=2+rng()%(top-1);
            Instance a{n,0,0,vector<Vec>(n),string(n,'.')};
            for(int u=1;u<n;u++){
                int p=rng()%u;
                if(i%3==1&&rng()%4)p=u-1;
                if(i%3==2&&u>2&&rng()%3==0)p=rng()%3;
                edge(a,u,p);
            }
            a.s=rng()%n;
            do a.t=rng()%n;while(a.t==a.s);
            int density=rng()%101;
            for(int u=0;u<n;u++)a.start[u]=u==a.s?'R':int(rng()%100)<density?'B':'.';
            test(a);
        }
    }else return 3;
    cerr<<"total "<<total<<" solved "<<solved<<" impossible "<<impossible<<" UNKNOWN "<<unknown<<"\n";
    return unknown?2:0;
}
