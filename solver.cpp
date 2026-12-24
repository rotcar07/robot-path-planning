// Robot path planning on unweighted, undirected trees. C++17.
// Suggested reading order: transition -> solve -> initial -> retreat -> Layer.
// For the basic recurrence, skip layer compression and the pruning bounds.
#include <bits/stdc++.h>
using namespace std;
using Vec = vector<int>;
const int INF = 100000000;

struct State {
    int f, h, c, cost;   // debt, early holes, late holes, cost
};
using List = vector<State>;

Vec prefix(Vec a) {
    sort(a.begin(), a.end());
    Vec p(1, 0);
    for (int x : a) p.push_back(p.back() + x);
    return p;
}
int tri(int x) { return x * (x + 1) / 2; }

// Each bucket uses two counts to look up an index into states.
struct Layer {
    int N, gap = 0;
    bool beforeFork = false;
    vector<Vec> pos;
    List states;
    explicit Layer(int n) : N(n+1), pos(11*N) {}

    int& slot(State s) {
        auto [f,h,c,w] = s;
        int group, row = f, col = h+c;
        // Store boundary states exactly: small f, small h, or zero c.
        if (f <= 1) { group = f; row = h; col = c; }
        else if (h <= 1) { group = 2+h; col = c; }
        else if (c == 0) group = 4;
        // Keep separate buckets for runs that started with one or two late holes.
        else if (!beforeFork && c == gap+1) group = 5;
        else if (!beforeFork && c == gap+2) group = 6;
        else {
            // A four-move saving pays for a sidestep at a neighboring fork.
            assert(beforeFork || c > gap+2);
            group = 7 + w % 4;
        }
        Vec &line = pos[group*N+row];
        if (line.empty()) line.assign(N, -1);
        return line[col];
    }
    void put(State s) {
        int &id = slot(s);
        if (id == -1) {
            id = states.size();
            states.push_back(s);
        } else {
            State &old = states[id];
            if (s.cost < old.cost || (s.cost == old.cost && s.h > old.h))
                old = s;
        }
    }
    List take() {
        for (State s : states) slot(s) = -1;
        List out;
        out.swap(states);
        return out;
    }
};

struct Solver {
    int n, s, t, d;
    vector<Vec> a;
    Vec occ, path, side, suf, dem;
    vector<Vec> supply, lower;
    int bound = INF-1;

    void collect(int u, int parent, int depth, Vec &holes) {
        if (!occ[u]) holes.push_back(depth);
        for (int v : a[u]) if (v != parent) collect(v,u,depth+1,holes);
    }
    void prepare() {
        Vec parent(n,-1), q{s};
        parent[s] = s;
        for (int i=0; i<(int)q.size(); ++i)
            for (int v : a[q[i]]) if (parent[v] == -1) {
                parent[v] = q[i];
                q.push_back(v);
            }
        path.clear();
        for (int u=t; u!=s; u=parent[u]) path.push_back(u);
        path.push_back(s);
        reverse(path.begin(),path.end());
        d = (int)path.size()-1;

        supply.assign(d+1,{});
        side.assign(d+2,0);
        suf.assign(d+1,0);
        dem.assign(d+1,0);
        lower.assign(d+1,Vec{0});
        Vec distances;
        for (int i=d; i>=1; --i) {
            int u = path[i];
            if (!occ[u]) supply[i].push_back(0);
            for (int v : a[u]) {
                if (v == path[i-1] || (i<d && v == path[i+1])) continue;
                if (i<d) side[i] = 1;
                collect(v,u,1,supply[i]);
            }
            sort(supply[i].begin(),supply[i].end());
            suf[i-1] = suf[i] + supply[i].size(); // remaining initial holes
            dem[i-1] = dem[i] + 1 + side[i];     // maximum remaining demand
            for (int &x : distances) ++x;
            for (int b : supply[i]) distances.push_back(b+1);
            lower[i-1] = prefix(distances);
        }
    }

    // Modes: 0 straight, 1 sidestep, 2 sidestep using a local branch hole.
    void transition(int i, int mode, bool visitFirst, const List &dp, Layer &next) {
        Vec holes = supply[i];
        int extra = mode ? 3 : 0;
        if (mode == 2) {
            auto it = upper_bound(holes.begin(),holes.end(),0);
            if (it == holes.end()) return;
            extra = *it + 1;
            holes.erase(it);
        }
        Vec p = prefix(holes);
        int need = (mode == 1 ? 2 : 1);
        for (auto [f,h,c,cost] : dp) {
            int base = cost + f+h+c + extra;  // charge one path edge
            bool deferred = !side[i] && f>=2 && h>=2 && c==0;
            int used = min(h,need-int(visitFirst && i==1));
            f += need-used;
            h -= used;
            if (mode) { h += c; c = 0; }     // release late holes after meeting local demand

            for (int k=0; k<(int)p.size(); ++k) {
                int F = max(0,f-k);
                int H = h + max(0,k-f);
                if (F > suf[i]) continue;
                if (base+p[k] > bound || H+c > dem[i]) break;

                // Straight: keep zero or one, always one if c > 0.
                // Sidestep: keep up to two. The second costs one extra move.
                int first = (c>0), last = mode ? 2 : 1;
                if (deferred) {
                    // Defer the choice until exit, then keep the last z positions.
                    bool finish = F<=1 || H<=1 || next.beforeFork;
                    last = finish ? next.gap : 0;
                }
                for (int z=first; z<=last; ++z) {
                    int g = H+c+z;
                    int w = base + p[k] + z*(z-1)/2;
                    if (g > dem[i] || w+lower[i][F]+(g+1)*(g+1)/4 > bound) break;
                    next.put({F,H,c+z,w});
                }
            }
        }
    }

    // Follow a rear branch to its first fork q. At len = 0 we park at the start.
    void retreat(Layer &start, int q, int parent, int len, Vec other) {
        int blocked = len ? occ[q] : 0;
        int stemSum = len && !occ[q] ? 1 : 0;
        while (a[q].size() == 2) {
            int v = a[q][0] == parent ? a[q][1] : a[q][0];
            parent = q; q = v; ++len;
            if (occ[q]) ++blocked;
            else stemSum += len;
        }
        if (a[q].size() < 3) return;

        vector<Vec> branches;
        Vec all;
        for (int v : a[q]) if (v != parent) {
            Vec part;
            collect(v,q,len+1,part);
            if (part.empty()) continue;
            branches.push_back(part);
            all.insert(all.end(),part.begin(),part.end());
        }
        int m = all.size();
        sort(all.begin(),all.end());
        // park[k][h] minimizes total depth for k child holes with h early exports.
        // Include any second parking fee. Choose x inside the parking branch and y outside.
        vector<Vec> park(m+1,Vec(m+1,INF));
        for (Vec &part : branches) {
            sort(part.begin(),part.end());
            Vec rest;
            set_difference(all.begin(),all.end(),part.begin(),part.end(),back_inserter(rest));
            Vec in = prefix(part), out = prefix(rest);
            for (int x=1; x<(int)in.size(); ++x)
                for (int y=0; y<(int)out.size(); ++y) {
                    int k = x+y, sum = in[x]+out[y];
                    park[k][y] = min(park[k][y],sum);
                    if (len>0 || y>0) park[k][k-1] = min(park[k][k-1],sum+2);
                }
        }
        for (int k=1; k<=m; ++k)
            for (int h=k-2; h>=0; --h) park[k][h] = min(park[k][h],park[k][h+1]);

        int b = len+1;
        auto D = [&](int h,int c) {
            int k = blocked+h+max(1,c-b);
            if (k>m || park[k][h]==INF) return INF;
            return 2*b + stemSum + park[k][h] - tri(b) + tri(min(b,max(0,c-1)));
        };
        Vec extra = prefix(other);
        for (int h=1; h<=b+m && h<=dem[0]; ++h)
            for (int c=0; c<=b+m && h+c<=dem[0]; ++c) {
                int w = D(h,c);
                if (w<INF)
                    for (int j=0; j<(int)extra.size() && h+c+j<=dem[0]; ++j)
                        start.put({0,h,c+j,w+extra[j]});
                if (len>0 && a[s].size()>=3) {
                    int e = D(1,1+h+max(0,c-2));
                    if (e<INF) start.put({0,h,c,e+3+(c>=2)});
                }
            }
    }

    List initial(bool visitFirst) {
        Layer start(n);
        Vec back;
        for (int v : a[s]) if (v!=path[1]) collect(v,s,1,back);
        Vec p = prefix(back);
        if (!visitFirst) {
            for (int c=0; c<=dem[0] && c<=(int)back.size()+1; ++c)
                start.put({0,0,c,p[max(0,c-1)]});     // no retreat
            retreat(start,s,path[1],0,{});
            if (a[s].size()>=3)
                for (int v : a[s]) if (v!=path[1]) {
                    Vec other;
                    for (int u : a[s]) if (u!=path[1] && u!=v) collect(u,s,1,other);
                    retreat(start,v,s,1,other);
                }
        }
        if (a[s].size()>=3)
            for (int h=1; h<(int)p.size(); ++h)
                for (int c=0; h+c<=dem[0]; ++c) {
                    int k = h + max(0,c-2);
                    if (visitFirst && k+1<(int)p.size())
                        start.put({0,h,c,6+p[k+1]-(c<2)});  // visit the next vertex and return
                    if (!visitFirst && k<(int)p.size())
                        start.put({1,h,c,5+p[k]+(c>=2)});    // borrow one hole from ahead
                }
        return start.take();
    }

    int solve(List dp, bool visitFirst, int width) {
        Layer next(n);
        for (int i=1; i<=d && !dp.empty(); ++i) {
            // Only the preview limits the width. The full pass uses width = 0.
            if (width && (int)dp.size()>width) {
                auto rank = [&](State x) {
                    return x.cost + x.h + x.c + (x.f<=suf[i-1] ? lower[i-1][x.f] : INF);
                };
                partial_sort(dp.begin(),dp.begin()+width,dp.end(),
                    [&](State x,State y){ return rank(x)<rank(y); });
                dp.resize(width);
            }
            next.gap = side[i] ? 0 : next.gap+1;
            next.beforeFork = side[i+1];
            transition(i,0,visitFirst,dp,next);
            if (side[i]) {
                transition(i,1,visitFirst,dp,next);
                transition(i,2,visitFirst,dp,next);
            }
            dp = next.take();
        }
        return dp.empty() ? INF : dp.front().cost;
    }
    int fast(bool preview=true) {
        if (s==t) return 0;
        prepare();
        bound = INF-1;
        for (bool visitFirst : {false,true}) {
            List start = initial(visitFirst);
            if (start.empty()) continue;
            if (preview && n>=24) bound = min(bound,solve(start,visitFirst,32)-1);
            bound = min(bound,solve(move(start),visitFirst,0)-1);
        }
        return bound+1==INF ? INF : bound+1+d;
    }
};

#ifndef TEST
int main() {
    ios::sync_with_stdio(false);
    cin.tie(nullptr);
    Solver z;
    if (!(cin>>z.n>>z.s>>z.t)) return 0;
    z.a.resize(z.n);
    z.occ.resize(z.n);
    for (int u=0; u<z.n; ++u) {
        int empty,k;
        cin>>empty>>k;
        z.occ[u] = !empty;
        z.a[u].resize(k);
        for (int &v : z.a[u]) cin>>v;
    }
    // Check that the input is an undirected tree before traversing it recursively.
    set<pair<int,int>> edges;
    for (int u=0; u<z.n; ++u)
        for (int v : z.a[u]) if (!edges.emplace(u,v).second) return 1;
    if ((int)edges.size()!=2*(z.n-1)) return 1;
    Vec seen(z.n), q{z.s};
    seen[z.s]=1;
    for (int i=0; i<(int)q.size(); ++i) {
        int u=q[i];
        for (int v : z.a[u]) {
            if (v<0 || v>=z.n || !edges.count({v,u})) return 1;
            if (!seen[v]) { seen[v]=1; q.push_back(v); }
        }
    }
    if ((int)q.size()!=z.n) return 1;
    int answer = z.fast();
    if (answer==INF) cout<<"No solution!\n";
    else cout<<answer<<'\n';
}
#endif
