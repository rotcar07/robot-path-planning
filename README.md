# Robot Path Planning on Trees

A robot needs to reach a goal on a tree. A single move slides either the robot or one blocker to an adjacent empty vertex. Each slide costs one. How few moves suffice if the blockers may finish anywhere?

This repository studies a dynamic program with **$O(n^3)$ time and $O(n^2)$ space**. The key observation is that sliding a blocker transports an empty space in the opposite direction. When the robot steps aside, previously blocked routes open up.

**Scope.** The solver assumes an unweighted undirected tree with indistinguishable blockers. The [original problem](https://www.luogu.com.cn/problem/P2775) is the motivation. The proof is a research draft awaiting independent review. Full acceptance on the online judge has not been established.

## Start here

1. Download [walkthrough.html](walkthrough.html) and open it locally. Switch between 12 individual moves and four edge crossings on the same six-vertex tree.
2. Read [the guide](guide.md) alongside [solver.cpp](solver.cpp). Start with `transition`, then see how `Layer` compresses the states.
3. Read [the proof draft](proof.md) for the argument covering robot trajectories that revisit the start.

## Run

Use GNU C++17. Run these commands from the repository root.

```sh
g++ -std=c++17 -O2 solver.cpp -o solve
./solve < example.in
./solve < debt.in
bash test.sh
```

The first two answers are `12` and `4`. The test script compiles the solver in a temporary directory and checks all seven inputs.

### Input and output

The first line contains `n s t`, the vertex count, start and goal. Vertices are numbered from 0 through $n-1$. For each vertex in order, give `free degree` followed by its neighbors. Set `free` to 1 for a vertex without a blocker, including the start, and 0 for a blocker. List each edge at both ends. The output is the minimum total move count or `No solution!`.

For example, [example.in](example.in) describes a path from 0 to 4 with a parking space at 5.

```text
6 0 4
1 1 1
1 2 0 2
1 3 1 3 5
0 2 2 4
0 1 3
1 1 2
```

## Verification

The following results were obtained locally. The exhaustive tests use one representative of each unrooted tree shape, then enumerate all ordered distinct start and goal vertices and all blocker sets excluding the start.

| Check | Cases | Result |
|---|---:|---|
| Multi-source BFS, 2–11 vertices | 32,422,556 | All matched |
| Forward IDA*, BFS and DP, 2–8 vertices | 201,372 | All matched |
| Random forward IDA* and DP, 2–12 vertices | 10,000 | All matched |
| Explicit and compressed DP | 30,000 | All matched |
| Starting cost tables | 20,000 | All matched |
| Generated frontiers at forks | 5,000 | All matched |

### Search physical moves

Use Python 3 for [trees.py](trees.py), which adds leaves and deduplicates tree shapes. [duel.cpp](duel.cpp) runs an independent [forward IDA* search](ida.cpp) and replays its solutions. The `one` mode prints a move trace. In the test harness, `-1` means impossible and `-2` means the search budget ran out. Neither IDA* run above exhausted its budget.

```sh
g++ -std=c++17 -O3 duel.cpp -o duel
./duel one < example.in
python3 trees.py 8 | ./duel all 5000000
./duel random 10000 12345 12 5000000

g++ -std=c++17 -O3 check.cpp -o check
python3 trees.py 11 | ./check 0
```

The last command is the longest test. It fixes a goal, runs BFS from every valid final configuration at once and compares the resulting distances with the solver.

### Check the optimizations separately

```sh
g++ -std=c++17 -O3 init.cpp -o init
./init
g++ -std=c++17 -O3 segments.cpp -o segments
./segments
g++ -std=c++17 -O3 compare.cpp -o compare
./compare 30000
```

The first test compares starting tables. The second feeds generated frontiers to both versions of the transition. The third checks the compressed solver against `slow()` in [reference.cpp](reference.cpp). These tests isolate implementation differences. The physical searches above also test the underlying model.
