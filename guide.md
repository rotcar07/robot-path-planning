# Why does the robot step aside?

Start with [the interactive walkthrough](walkthrough.html). Open the downloaded file in a browser and use the arrow keys. Sections 1–3 show how to write the main loop in [solver.cpp](solver.cpp). Section 4 handles a branching start. Section 5 explains the cubic time bound. Section 6 connects the model to physical moves.

## 1. Count the same trip twice

Take the path $0,1,2,3,4$ and attach leaf 5 to vertex 2. The robot starts at 0 and wants to reach 4. Blockers A and B start at 3 and 4. Everything else is empty.

If the robot stays on the path, it blocks the junction when it reaches 2. Moving the blockers earlier cannot get them past the robot, and the single parking space at 5 cannot hold both. Instead, let the robot take that parking space.

| Mover | Route | Moves |
|---|---|---:|
| Robot | $0\to1\to2\to5$ | 3 |
| A | $3\to2\to1\to0$ | 3 |
| B | $4\to3\to2\to1$ | 3 |
| Robot | $5\to2\to3\to4$ | 3 |

The trip takes 12 moves. Read the middle two rows backwards. Moving A from 3 to 0 **sends a hole from 0 to 3**. Moving B sends another from 1 to 4.

Why did those holes have to wait? The robot separated the two ends of the path. When it parked at 5, the route through 2 opened up.

**A hole can be used again once the robot gets out of the way.** The dynamic program records when that happens.

## 2. Three counts at each cut

Write the main path from $s$ to $t$ as $v_0,\ldots,v_d$. After processing $v_i$, imagine a cut just before $v_{i+1}$. Each future robot position will need a hole. A *sidestep* is a round trip from a path vertex to a neighbor off the path. Blockers can cross the junction while the robot waits there.

| Count | What crosses the cut | When it can be used |
|---|---|---|
| Debt $f$ | Demands on the left still missing a source | Must be paid by initial holes on the right |
| Early $h$ | Holes promised from left to right | Starting at the next vertex |
| Late $c$ | Holes promised from left to right | Only for vertices strictly beyond the next sidestep |

Each path edge costs $f+h+c$ in hole transport. Add the robot's $d$ forward moves once at the end. The field `cost` excludes them.

**Why keep both debt and early holes?** The debt might be for the junction itself. An early hole released when the robot parks at that junction arrives too late to serve the junction, even though it can serve any later vertex.

Recount the same trip by cuts. Each row shows just the state used by this solution.

| After | $(f,h,c)$ | Added cost | Reason |
|---|---|---:|---|
| 0 | $(0,0,1)$ | 0 | Reserve the hole the robot will leave at 0. |
| 1 | $(0,0,2)$ | 1 | Vertex 1 serves itself, then becomes a second late hole. |
| 2 | $(0,2,0)$ | $2+2$ | Both 2 and 5 are empty. Park at 5 and release both holes. |
| 3 | $(0,1,0)$ | 2 | Two holes cross the edge and one stays at 3. |
| 4 | $(0,0,0)$ | 1 | The last hole reaches 4. |

The sum is six units of transport, two for parking and four for walking. The first table is chronological. This one assigns costs to edges. Only the totals must agree.

### A case with debt

In [debt.in](debt.in) the path is $0,1,2,3$, the goal is **2** and only 1 is blocked. After processing 1, record $(1,0,0)$. At 2 we find two local holes, at depths zero and one. One pays the debt and the other serves 2. We pay one for crossing the edge, one for depth and two robot moves, for a total of four.

In physical order, move the blocker from 1 to 2 to 3, then walk the robot to 2. This is why we collect holes beyond the goal.

## 3. The transition in five steps

Assume first that $s$ is a leaf. The two initial states $(0,0,0)$ and $(0,0,1)$ both cost zero. The second reserves the start for later use.

Assign each off-path vertex to its nearest path vertex. Let $b_1\le\cdots\le b_m$ be the depths of initial holes assigned to the current vertex. Include depth zero if the vertex itself is empty.

| Mode | Demand $r$ | Extra cost | Available local holes |
|---|---:|---:|---|
| Straight | 1 | 0 | All |
| Sidestep supplied through the path | 2 | 3 | All |
| Sidestep supplied within its branch | 1 | $b+1$ | Remove the smallest positive depth $b$ |

Sidesteps require an internal path vertex with a side branch. The second mode pays two for the round trip and one to move a hole into the parking space. The third moves a hole of depth $b$ to its own branch entrance for $b-1$, then pays two for the trip. Swapping local sources lets us choose the shallowest positive depth.

For each mode choose the number $k$ of remaining local holes to use and the number $z$ of new late holes to reserve. Write $x^+=\max(x,0)$. These steps correspond to `transition`.

1. **Cross the edge.** Set $w\gets w+f+h+c+\text{extra}$.
2. **Serve this vertex.** Take $u=\min(h,r)$ and set $f\gets f+r-u$ and $h\gets h-u$.
3. **Release old holes.** On a sidestep set $h\gets h+c$ and $c\gets0$. Doing this before step 2 would let the robot use a hole before it parks.
4. **Use local holes.** Pay the sum of the first $k$ remaining depths. Simultaneously set $(f,h)\gets((f-k)^+,h+(k-f)^+)$.
5. **Reserve for reuse.** Set $c\gets c+z$. A straight step allows zero or one. A sidestep allows zero, one or two. Keeping two costs one extra to bring the parking hole back to the path.

Keep the minimum cost per state. Accept only $(0,0,0)$ at the end. No future hole can pay a debt there and no future demand can use an outstanding promise.

### Three exchanges that avoid enumerating matchings

- **Spend early holes first.** If an early hole skips the current vertex and a farther initial hole serves it, swapping their destinations cannot increase path distance.
- **Pay debt before exporting local holes.** If a local hole travels right while a farther hole travels left to pay debt, swap the destinations and remove the overlap.
- **Reserve the latest possible holes.** All late holes created between sidesteps wait for the same release. Replace an earlier reservation with a later skipped straight vertex to shorten transport. Thus a straight step with $c>0$ can require $z=1$. To keep one fewer hole, skip the earlier reservation in the first place.

This last exchange is what makes the compression in Section 5 possible.

## 4. When the start has branches

A retreat lets the robot park somewhere behind $s$ so holes can cross $s$ before the main trip begins. Each starting maneuver returns the robot to $s$. A rear branch is any branch at $s$ except the one containing $v_1$. Let $W(k)$ sum the nearest $k$ rear hole distances to $s$ and treat insufficient supply as infeasible. Only the first case allows $h=0$.

### Stay at the start

State $(0,0,c)$ costs $W((c-1)^+)$. The start itself supplies one free late hole.

### Park at a fork

The function `retreat` handles parking at $s$ and parking at the first fork down a rear branch with the same formula. Let the fork $q$ be at distance $\ell$ and the parking space one step farther, at $b=\ell+1$. The corridor excludes $s$ and includes $q$. Let $m$ count its blockers and $S$ sum its initial hole depths. For parking at the start, $\ell=m=S=0$.

To export $h$ early holes and reserve $c$ late ones, select this many holes from child branches of $q$:

$$k=m+h+\max(1,c-b).$$

Clear $m$ corridor positions and set aside $h$ early exports. At least one parking hole must remain. The start and corridor can already supply $b$ late holes. Use the parking space and deeper holes for any additional ones.

Let $\mathrm{park}[k][h]$ minimize the total selected child depths measured from $s$, including any second parking fee. Try each parking branch. Take the shallowest $x\ge1$ holes inside it and the shallowest $y=k-x$ outside.

- For $y\ge h$, one stop suffices.
- With two contributing branches, two extra moves let the robot change parking spaces. When $q\ne s$, even with a single contributing branch, we can move a parking hole through $q$ to a different branch entrance before departure for at most two extra moves. Either option supports $h\le k-1$, subject to the formula for $k$ above.

Record the largest supported early count per choice, then take suffix minima over $h$. Write $T(x)=x(x+1)/2$. We obtain

$$D_\ell(h,c)=2b+S+\mathrm{park}[k][h]-T(b)+T\big(\min(b,(c-1)^+)\big).$$

The two triangular numbers refer to the same row of vertices. We priced every hole as if it traveled to $s$. To prepare the corridor and parking space, the holes stop at depths $1,\ldots,b$, saving $T(b)$. Exporting them later restores those distances, nearest first. Other rear branches may add late outputs at their distances to $s$.

### Three more ways to start

These require at least two rear branches at $s$. Put $a=h+(c-2)^+$ and write $[P]$ for 1 if $P$ holds and 0 otherwise.

| Maneuver | Starting cost | Change to the recurrence |
|---|---|---|
| Visit $v_1$ and return to move a parking hole across $s$ | $6+W(a+1)-[c<2]$ | Reserve $v_1$ itself for a forward initial hole. Use $u=\min(h,r-1)$ on the first step. |
| Borrow a forward hole to switch branches | $5+W(a)+[c\ge2]$ | Start with $f=1$. Charge the loan distance along the path. |
| Park at a deeper fork, then switch at $s$ with $\ell>0$ | $D_\ell(1,1+a)+3+[c\ge2]$ | None |

The three extra moves in the last row deliver an early hole to another entrance and take the robot there and back. The first row requires a separate pass, identified by `visitFirst`. The other starting states share one pass.

## 5. Compressing the state space

Storing $(f,h,c)$ directly takes up to $O(n^3)$ states per layer. We will keep the transition and change only when we choose $c$ and which candidates share a slot.

### 5.1. At equal cost, favor early holes

Fix $f$ and $g=h+c$. For equal cost, keep the larger $h$. An early hole can always wait.

Here is the algebra for the greedy recurrence. Put $a=f-g$. Under the same choice of mode, $k$ and $z$, the next balance is $a'=a+r-k-z$, independent of the split between early and late supplies. After meeting local demand but before taking local holes, we have

$$f_{\mathrm{mid}}=\max(f,a+c+r).$$

We are past the exceptional first step. For the same $a$, a state with no larger $f,c$ still has no larger $f,c$ after identical choices. Its $g=f-a$ is also no larger, so it pays no more for crossing. If the original state must reserve one hole, the replacement may also do so. Repeat to the goal.

### 5.2. Four moves pay for a sidestep

Suppose the next vertex offers a sidestep. Consider candidates with $f,h\ge2$ and $c>0$ at fixed $f,g$. Candidate A is at least four moves cheaper than B, but might have fewer early holes.

If B takes a sidestep, both candidates can meet the demand and release all late holes. Choosing identical local supplies gives identical states.

If B goes straight, let A take a path-supplied sidestep and reserve two holes. That costs $3+1=4$ extra. The table includes the new reservations and omits the identical contribution from local supplies.

| Choice | Early | Late | Total |
|---|---:|---:|---:|
| B goes straight and reserves one | $h_B-1$ | $c_B+1$ | $g$ |
| A parks and reserves two | $g-2$ | $2$ | $g$ |

Both add the same $(k-f)^+$ early holes. Since $c_B\ge1$, we have $g-2\ge h_B-1$. By Section 5.1, A can replace B.

**Implementation.** Group costs by their remainder modulo four. Keep the cheapest in each group and break ties by larger $h$. Different costs in the same group differ by at least four. We store the full cost and use the remainder only as a bucket index.

### 5.3. Between forks

A *fork* is an internal path vertex that permits a sidestep, even if we go straight there. Let $L$ be the number of straight vertices processed since the last fork. Only states with $f,h\ge2$ need the following argument. Store the others exactly.

**Case 1. We left the last fork with $c_0>0$.** Every straight vertex reserves one more hole, so $c=c_0+L$.

Keep separate exact slots for $c_0=1,2$. For $c_0\ge3$, we can still group costs modulo four. Such a state must have gone straight at the preceding fork with at least two old late holes. At that fork we could instead have parked and kept two holes, paying four more. This gives a companion state with $c_0=2$. It can follow the same choices of $k$ with enough early holes throughout the run. At the current cut its $c=L+2$ gives it at least as many early holes as every candidate with $c_0\ge3$ at this $f,g$.

Thus if A is at least four cheaper than B in the latter group, **A's companion** can replace B. This is why we keep the separate slot for $c_0=2$. If that slot has acquired a cheaper copy of the companion, the replacement still works.

**Case 2. We left the last fork with $c_0=0$.** If we plan to reserve $z$ of the next $L$ straight vertices, take the last $z$ by the suffix exchange in Section 3. Their additional cost up to the current cut is exactly

$$0+1+\cdots+(z-1)=z(z-1)/2.$$

These holes cannot be used during the run and have no effect on $f,h$. Carry only $c=0$ until one of two events, then try $0\le z\le L$ and add this price.

- Either $f$ or $h$ first falls to one or below.
- The next vertex is a fork. Use the four buckets of Section 5.2 immediately.

Why is the full length $L$ available? On a straight step, if both outgoing counts $f,h$ are at least two, both incoming counts must have been at least two. Local supplies can raise $h$ only after paying off all debt. With enough early holes, $f$ cannot increase. Tracing such a state backward therefore reaches the preceding fork. At the start $f\le1$, so the first straight run cannot generate a spurious interior state.

### 5.4. Accounting for time and memory

The first five buckets of `Layer` fix $f=0,1$, $h=0,1$ or $c=0$. Add two exact buckets and four remainder buckets to get 11 two-dimensional tables. Rolling the layers uses $O(n^2)$ memory.

Let $m_i$ be the number of initial holes assigned to vertex $i$. Ordinary transitions take $O(n^2\sum_i(1+m_i))=O(n^3)$ in total. Count the deferred suffix choices separately.

- A run ending before a fork costs at most $O(n^2 L)$ extra. All run lengths together sum to at most $n$.
- A nonterminal vertex within a run has no side branch, so $m_i\le1$. To leave the interior from $f,h\ge2,c=0$, we must enter with $f=2$ or $h=2$. Only $O(n)$ candidates meet this condition. Each tries at most $O(n)$ suffix sizes, for $O(n^2)$ per layer. The goal can have many attached vertices, but zero remaining demand rules out all $z>0$ immediately.

For a retreat region of size $m$, including its corridor and subtrees, enumerating the parking branch, inside and outside counts and additional rear supplies costs at most $O(m^3+m^2n)$. We process the whole start once and the deeper rear branches are disjoint. Their sizes sum to $O(n)$. The total bounds are **$O(n^3)$ time and $O(n^2)$ space**.

For $n\ge24$ a width-32 preview can find an upper bound before the unrestricted pass. The remaining $f$ demands must pay at least the sum of distances to the nearest $f$ initial holes on the right. The $g$ rightward supplies can be consumed at most two per vertex, so they pay at least $\lfloor(g+1)^2/4\rfloor$ more. These are the bounds in `lower` and `bound`. Call `fast(false)` to disable the preview.

## 6. What about trajectories that backtrack?

The model gives a value $D(X)$ at every configuration $X$. To justify it for arbitrary robot motion, including repeated retreats, we need two directions.

1. Execute each finite matching. With the robot stationary, holes can move within each component left by deleting the robot. Prepare the initial forward holes, then use the holes released at each stop. This gives $OPT(X)\le D(X)$.
2. Prove $D(X)\le1+D(Y)$ for every legal move $X\to Y$. Apply this along an actual optimal route. The value at the goal is zero, giving $D(X)\le OPT(X)$.

The delicate part is that the rear branches change when the robot crosses an edge. This is why Section 4 includes the additional maneuvers. The [proof draft](proof.md) checks the cases. It still awaits independent review. See the [test instructions](README.md#verification) for the independent searches and comparisons.
