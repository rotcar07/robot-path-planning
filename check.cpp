#define TEST
#include "solver.cpp"
mt19937 rng(3839);
long long tests;
void check(Solver&z,int count){
    int n=z.n,N=1<<n,t=z.t;
    vector<int> dis(N*n,-1),q;
    auto add=[&](int r,int m,int dist){int id=r*N+m;if(dis[id]<0)dis[id]=dist,q.push_back(id);};
    for(int m=0;m<N;m++)if(!(m>>t&1))add(t,m,0);
    for(int j=0;j<(int)q.size();j++){
        int id=q[j],r=id/N,m=id%N,empty=(N-1)^m^(1<<r);
        for(int u=0;u<n;u++)if(!(empty>>u&1))for(int v:z.a[u])if(empty>>v&1){
            if(u==r)add(v,m,dis[id]+1);
            else add(r,m^(1<<u)^(1<<v),dis[id]+1);
        }
    }
    z.occ.resize(n);
    for(int j=0;j<(count?count:n*N);j++){
        int id=count?rng()%(n*N):j;
        int r=id/N,m=id%N;if((m>>r&1)||r==t)continue;
        z.s=r;for(int i=0;i<n;i++)z.occ[i]=m>>i&1;
        int ans=z.fast(false);if(ans>=INF)ans=-1;tests++;
        if(ans!=dis[id]){
            cerr<<"ERROR expected "<<dis[id]<<" got "<<ans<<" case "<<tests<<endl;
            cout<<n<<" "<<r<<" "<<t<<'\n';
            for(int i=0;i<n;i++){cout<<1-z.occ[i]<<" "<<z.a[i].size();for(int v:z.a[i])cout<<" "<<v;cout<<'\n';}exit(1);
        }
    }
}
int main(int argc,char**argv){
    int n;while(cin>>n){
        Solver z;z.n=n;z.a.resize(n);
        for(int i=1,x;i<n;i++){cin>>x;z.a[x].push_back(i);z.a[i].push_back(x);}
        for(z.t=0;z.t<n;z.t++)check(z,0);
    }
    cerr<<"exhaustive "<<tests<<endl;
    for(int rep=0;rep<(argc>1?atoi(argv[1]):0);rep++){
        Solver z;z.n=n=7+rng()%7;z.a.resize(n);
        for(int i=1;i<n;i++){int x=rng()%i;if(rep%2&&rng()%3)x=i-1;z.a[x].push_back(i);z.a[i].push_back(x);}
        z.t=rng()%n;check(z,100);
    }
    cerr<<"total "<<tests<<endl;
    return 0;
}
