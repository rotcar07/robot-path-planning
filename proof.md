# Robot Path Planning on Trees

## A proof by local inequalities

This is a research draft for independent review. It concerns finite unweighted undirected trees, indistinguishable blockers, moves to adjacent empty vertices and a goal that constrains only the robot. Let $D$ be the minimum certificate cost defined below and $OPT$ the minimum number of physical moves. An infeasible minimum is $+\infty$.

The [guide](guide.md) introduces the recurrence and proves the compression bound. This appendix explains why the recurrence models the moves. Section 2 defines a matching, Section 3 describes six ways to start, and Sections 4–7 check the effect of one legal move. Section 8 connects the matching to the code. Here $P$ denotes the guide's $D_0$. The implementation runs $T$ separately and minimizes $B$ together with the other starts.

## 1. Why local inequalities suffice

Call a vertex a *hole* if it has no blocker. This includes the robot's vertex. A robot move preserves the set of holes. A blocker move transports a hole in the opposite direction. The robot obstructs hole transport through its current vertex.

Fix the goal $t$. We need three properties.

1. Every finite certificate can be executed at a cost at most its stated cost.
2. At the goal, $D=0$.
3. For each legal move between configurations $U,V$, we have $D(U)\le 1+D(V)$. Moves are reversible, so the reverse inequality with $U,V$ exchanged also holds. Use inequalities in the extended reals throughout to avoid subtracting infinities.

Applying the third property along an actual solution gives $D\le OPT$. The first gives $OPT\le D$. This approach avoids imposing a shape on an arbitrary optimal trajectory. In particular, the robot may return to its start after visiting the component containing the goal.

For example, take edges $(1,0),(1,2),(2,5),(1,3),(3,4)$, start 1, goal 4 and blockers at 0 and 3. Unrestricted BFS gives 13 moves. Forbidding just the robot move $3\to1$ raises the answer to 15. See also the [paper by Papadimitriou et al.](https://people.csail.mit.edu/madhu/papers/1994/robot-full.pdf) for background.

## 2. Certificates along the main path

Root the tree at $t$. At a nonterminal start $s$, its parent is the forward neighbor. Its child subtrees are the rear branches. Write the main path as $v_0=s,v_1,\ldots,v_d=t$. A certificate selects a starting maneuver and then advances along this path. At each internal vertex the robot may make one round trip to an off-path neighbor. Call this a *sidestep*.

### 2.1. Transporting holes

Hold the robot still and delete its vertex. Within any one remaining component, pair distinct known holes with distinct target vertices. We can empty every target for at most the sum of the paired distances. Include self-pairs for any additional holes we need to preserve.

First match every common source and target to itself. Swapping partners to do so cannot increase cost by the triangle inequality. For any remaining pair $u\to v$, skip it if $v$ is already empty. Otherwise list the blockers along the simple path from $u$ to $v$ in order. Move the first to $u$ and each subsequent blocker to its predecessor's old vertex. The total travel is the path length, and every intermediate vertex ends with its original occupancy. Repeat for each pair. Extra holes cause no trouble because holes have no identities.

### 2.2. Demands and supplies

Each $v_i$ for $i\ge1$ demands one hole. A sidestep adds one demand at the chosen neighbor. Charge $d$ for forward robot motion and two per sidestep. Match every demand to one source, using each source at most once. Charge tree distance for each pair, with the special borrowing convention below.

- **Forward initial holes** lie in the component of $t$ after deleting $s$. Each can serve any first use or the borrowing request below.
- **Starting exports** consist of $h$ early and $c$ late holes. The starting table includes costs up to $s$. Add the distance from $s$ to each destination. Early holes can serve any path demand. Late holes can serve only demands strictly beyond the first sidestep. Type $T$ additionally requires an initial forward hole for $v_1$ itself.
- **Reuse** makes a previously served path vertex and its parking neighbor available as separate sources. A source at index $i$ may serve index $j$ exactly when some sidestep $k$ satisfies $i<k<j$. Even a hole used for parking must wait for a later sidestep. A hole from within its own parking branch reaches the branch entrance at cost depth minus one. A hole arriving from another direction pays one extra. Exporting a parking hole later also costs one extra to leave the branch.

Unused exports can be discarded. Equivalently, select fewer supplies and charge an edge only when a supply traverses it. An early hole can replace a late one. The converse can fail.

### 2.3. Scheduling the matching

With the robot at $s$, move the forward initial supplies to their first destinations. Leave any borrowed hole at its source for now. If another forward supply targets that source, exchange their assignments until the conflict disappears. Borrowing is priced via $s$, so the triangle inequality guarantees no increase. If an early export targets the borrowed source, handle both transports together as in type $B$ below.

Complete the starting maneuver and early deliveries, then walk to the first sidestep. During each stop, deliver the earlier holes that have just become usable. Each source projects strictly to the left of the stop and its destination lies strictly to the right. Their path avoids the parked robot. Preserve the current junction and all other prepared demands by Section 2.1. Repeat to reach the goal. Prepared vertices may be occupied temporarily during transport, provided all still-needed holes are restored at the end of that operation.

## 3. Starting costs

Costs include extra robot motion around the start and transport up to the start. Write $[P]$ for an indicator, $u^+=\max(u,0)$ and $T_j=j(j+1)/2$. Let $W_A(k)$ sum the distances to the $k$ nearest initial holes in $A$ from the current origin. Insufficient supply costs infinity. Without a subscript, $W$ uses all rear branches, excluding the origin. Define

$$L(h,c)=h+\max(1,c-1),\qquad e(c)=[c<2].$$

All types except $N$ require $h\ge1$.

### 3.1. No retreat $N$ and parking at the start $P$

Type $N$ exports only $c$ late holes at cost $W((c-1)^+)$. The start itself is free.

Type $P$ needs at least two rear branches. Select $L=L(h,c)$ rear holes with depth sum $S$. Choose a branch containing a selected hole for parking. If at least $h$ selected holes lie outside it, a single stop costs

$$2+S-e(c).$$

When at least two branches contribute, a second stop costs two more and removes the outside-count condition. Minimize over both options.

For a single stop, bring a hole of depth $b$ to the branch entrance for $b-1$. Park there, deliver $h$ other holes forward, then return to $s$. For late exports use $s$ first and the entrance second. Exporting the entrance restores the missing unit of cost, explaining $-e(c)$.

For two stops, designate an early export and the final parking hole in different branches. Prepare both entrances from their own branches. Park first on the early export's branch and deliver all early exports outside it. Switch via $s$ to the final parking hole and deliver the rest, including the first parking hole.

### 3.2. Visiting first $T$ and borrowing $B$

Both require at least two rear branches.

**Type $T$** requires an initial forward supply at $v_1$. Its cost is $6+W(L)-e(c)$. If multiple branches contribute, $P$ is cheaper. Otherwise visit $v_1$, transfer a reserved hole via $s$ to another branch entrance, return to $s$, park there in the other branch and deliver early exports. The robot takes four extra steps and transferring the parking hole adds two. An already empty entrance can be used directly.

**Type $B$** borrows one forward initial hole. Charge its distance to $s$ separately in the path matching. The starting cost is

$$5+W\big(h+(c-2)^+\big)+[c\ge2].$$

When $h=1$, replace this option by $N$. Match the borrowed hole directly to the unique early export's target. By the triangle inequality this costs no more. The remaining $c$ late exports need only $(c-1)^+$ rear holes, already available.

Suppose $h\ge2$. If several branches contribute, designate the shallowest selected holes in two different branches as early exports. If only one contributes, choose a second branch with no selected hole. Park at the first entrance. Bring the borrowed forward hole to the second entrance while delivering early exports outside the first branch. If the second entrance is itself such an export, it is replenished in this matching. All these endpoints belong to one component after deleting the first parking vertex, so Section 2.1 applies. Switch branches and deliver the early exports from the first branch. Charge one more if the borrowed parking hole is exported again. An empty unselected entrance can be used directly, preserving the upper bound.

### 3.3. Retreat to a deeper fork $D_l$

Follow a child through a corridor to the first vertex $q$ with at least two children. Write $l=\operatorname{dist}(s,q)\ge1$, $b=l+1$ and let $A$ be the whole rear branch containing $q$. The corridor includes $q$ and excludes $s$. Choose

$$M=h+\max(b,c-1)$$

holes in $A$, including every initial corridor hole. With distance sum $S$, the cost is

$$D_l(h,c)=2b+S-T_b+T_{\min(b,(c-1)^+)}+\delta.$$

Minimize over legal selections. The surcharge $\delta$ is zero if some selected child branch of $q$ has at least $h$ selected child holes outside it, and two otherwise. Corridor holes do not count as child holes. Other rear branches may independently supply additional late holes at their distances to $s$.

Let the corridor contain $m$ blockers. Use $m$ selected child holes to clear it by moving holes through $q$ toward $s$ without visiting $s$. We also need $h$ early supplies and at least one parking hole. For $\delta=0$, reserve the parking hole and $h$ outside exports first, then assign the corridor holes. For $\delta=2$ with multiple contributing branches, reserve parking positions in two branches as in $P$. If all selected holes come from one branch, transfer a hole through $q$ to another entrance before departing. This costs two extra and is possible because $q\ne s$. Prepare the corridor and parking vertices by Section 2.1, preferring an existing hole at a parking vertex.

Walk through the cleared corridor, park, deliver early exports and return. Now $s$ and the vertices at distances $1,\ldots,b$ along the corridor through the parking vertex are holes. Relative to charging all selected distances to $s$, preparation saves $T_b$. Re-exporting the nearest late holes restores $T_{\min(b,(c-1)^+)}$. Deeper late exports already pay full distance.

### 3.4. Switching branches after a deep retreat $E_l$

When $s$ has another rear branch, allow

$$E_l(h,c)=D_l\big(1,1+h+(c-2)^+\big)+3+[c\ge2].$$

Use only $A$ for the inner $D_l$. Send one early hole to another rear entrance at the start, adding one. Back at $s$, park in that entrance and return, adding two. While parked, deliver $h$ previously late supplies from $A$ early. Add one if reusing this parking hole. An already empty entrance can only reduce the cost.

These six constructions give upper bounds. We next check local inequalities without assuming that an optimal trajectory itself has any particular form.

## 4. Moving a blocker one edge

Fix the robot at $s$. The corresponding hole moves one edge without crossing $s$. In the forward component, keep the same assignments and move the source by one. The cost increases by at most one, including for a loan or the required first hole of $T$. For now the matching is arbitrary. Section 8 justifies greedy evaluation.

In the rear, the selected holes of $N,P,T,B$ stay in their branches, so again the increase is at most one. For $D_l$, consider the boundary at $q$.

- Inside the corridor or inside a single child branch of $q$, follow the moving hole.
- If a hole enters $q$ from a child branch and was selected, $S$ falls by one and $\delta$ rises by at most two. If unselected, include this new corridor hole and drop any selected child hole. Then $S$ falls by at least one, with the same bound.
- If a hole leaves $q$ for a child branch, $S$ rises by one. A qualifying parking branch still qualifies, so $\delta$ cannot rise.

Type $E_l$ inherits the bound from $D_l$. The comparison works in either direction.

## 5. Preparing to compare two robot positions

Let $x$ be a child of $y$, both free of blockers. Compare the costs with the robot at each of them. If $y=t$, one step suffices. Otherwise let $z$ be the parent of $y$. As viewed from $y$, let $A$ be the subtree of $x$ and $B$ the union of all other child subtrees. Measure $W_A,W_B$ from $y$. Vertex $x$ is a known hole at distance one in $A$. Write $W_x$ for the rear branches of $x$ measured from $x$.

Compare certificates at the cut just beyond $y$. For the same total number of exports, increasing the early count preserves every feasible continuation. Preserve any outstanding loan from an initial forward supply as well. Costs beyond the cut are charged separately.

### 5.1. Combining the start at $x$ with the visit to $y$

Starting at $x$, let $y$ serve itself first. For type $B$ at $x$, use the hole at $y$ for the loan and replenish $y$ with one early export. For $T$, self-supply at $y$ meets the required condition.

To see why, suppose the hole at $y$ had another destination and a different source served $y$. Redirect that source to the old destination, using the triangle inequality. For $B$, if a farther hole supplied the loan, use $y$ instead and give the farther hole the old assignment of $y$. If another supply still serves $y$, replace it by an early export from $x$ and let the displaced supply take that export's assignment. Every path from $x$ to the right goes through $y$, so the cost cannot rise. Omit unused early exports or select a plan with fewer exports.

Write $C$ for the starting cost at $x$, $h,c$ for its outputs and $b_0\in\{0,1\}$ for the loan indicator. After serving $y$ but before deciding on a sidestep there, the early count from $A$ and the accumulated cost are

$$a=h-b_0,\qquad K=C+h+c+b_0.$$

This includes all hole crossings of $xy$ and excludes the robot's own step. Going straight keeps $c$ late and permits up to one additional late hole from $y$. A sidestep releases all $c$ and creates $j=0,1,2$ new late exports at surcharge $[j=2]$.

### 5.2. Three estimates

**I.** We have $K\ge W_A(a+c)$. For $a>0$ we also have

$$K\ge W_A(a+\max(1,c))+2-[c=0]. \tag{1}$$

**II.** If $a>0$, the first fork reached from $y$ via $x$ admits a retreat satisfying

$$D_l^A(a,c+1)\le K+2. \tag{2}$$

**III.** Conversely, suppose $y$ starts with $D_l^A(a,c+1)$ and $a>0$. Starting at $x$, one can reach $y$ and supply the same $a,c+1$ without a sidestep at $y$, with $K\le D_l^A(a,c+1)$. Charge the robot step separately.

For the calculation, the $i$-th smallest selected depth is at least $i$ for $1\le i\le b=l+1$, since the corridor does not branch before the fork. The sum of the extra depths beyond $h+(c-1)^+$ selections covers the discount $T_b-T_{\min(b,(c-1)^+)}$. In particular,

$$D_l(h,c)\ge 2b+W_A(h+(c-1)^+). \tag{3}$$

If retaining $h+\max(1,c-1)$ holes instead, subtract $[c<2]$ from the resulting lower bound. Combine selections for late supplies from other rear branches. Equation (3) gives the refined bound for $E_l$ as well. The formulas for $P,T$ give it directly with their respective parking costs. For $B$ put $h=a+1$. It selects exactly $a+\max(1,c-1)$ holes, with two extra crossings in $K$. Substituting

$$W_A(k)=k+W_x(k-1)\quad(k\ge1)$$

proves I. For $a=0$, type $N$ takes the nearest $c$ holes and type $B$ with $h=1$ also has enough budget.

For II and III, first suppose $x$ has only one child. Moving the origin from $x$ to $y$ increases $b$ by one and selects one extra hole, namely $x$. Every existing depth rises by one and the parking condition is unchanged. Subtraction gives, for $l\ge2$,

$$D_l^A(a,c+1)=D_{l-1}^{x}(a,c)+a+c+2. \tag{4}$$

A leaf $x$ cannot yield $a>0$. If $x$ has at least two children, then $l=1$. Define a relaxed $P^*(a,c)$ at $x$ allowing all selected holes in a single branch, charging two extra whenever a single stop fails the outside-count condition. Substituting $b=2$ gives

$$D_1^A(a,c+1)=P^*(a,c)+a+c+2. \tag{5}$$

At $x$, both $P$ and $T$ cost at least $P^*$. A deeper retreat or branch switch costs at least $P^*$ by the refined bound and $2b\ge4$. Type $B$ with $h=a+1$ and its extra two crossings also suffices. This proves II. For III, reverse (5). Use $P$ when several branches contribute. For just one branch, use $T$, which costs at most two more than $P^*$ and is allowed because $y$ starts empty.

We also need monotonicity. At fixed total output, turning one early export into a late one in $D_l$ cannot raise cost as long as at least one early export remains. When $M$ stays fixed, the surcharge cannot rise. When $M$ falls by one, dropping a child hole saves at least $b$, covering the increase in the triangular term. If the original surcharge was zero, keep the parking hole and drop one of the original early exports. Thus

$$D_l^A(1,a+c)\le D_l^A(a,c+1). \tag{6}$$

## 6. Changing a certificate from $x$ to $y$

We prove $D(y)\le1+D(x)$. The old certificate already pays for $x\to y$, so we may spend **$K+2$** plus its other costs at $y$.

Let $m$ initial holes selected in $B$ have depth sum $S_B$. As forward initial holes, they are early supplies except for direct delivery to a parking neighbor. After the exchange in Section 5.1 the start at $x$ uses none of them.

### 6.1. Going straight

Allow $c+1$ late supplies and discard any surplus.

- If $a=m=0$, use $N$.
- If $a=0,m>0$, park at $x$ with one stop of type $P$. Take $m$ early supplies from $B$ and retain $\max(1,c)$ holes from $A$. The cost is at most $K+S_B+2$. When $c=0$, selecting $x$ costs one, canceled by the discount for leaving the parking hole unused.
- If $a>0,m>0$, select $a+\max(1,c)$ from $A$ and $m$ from $B$. Two-stop $P$ works for at most $K+2+S_B$ by (1).
- If $a>0,m=0$, apply II.

### 6.2. Taking a sidestep

The old sidestep provides another two units of budget. Let $j\in\{0,1,2\}$ count newly created late exports.

1. **Direct parking supply from $B$.** There are $a+c+m-1$ early exports and budget $K+S_B+3+[j=2]$, after deducting the unit saved by direct delivery. For zero early exports use $N$. Otherwise, if $a+c>0$, take $a+c$ holes from $A$ and $m$ from $B$ for two-stop $P$. If $a+c=0$, take $m-1$ from $B$ and park at $x$.
2. **An early parking supply from $A$.** Now $a>0$. The budget is $K+S_B+5+[j=2]$ with the same $a+c+m-1$ early exports. With a supply from $B$, use two-stop $P$ as above. Without one and with positive early count, put $h'=a+c-1$ and use $E_l^A(h',j)$. Equations (2) and (6) give $D_l^A(1,a+c)+3+[j=2]\le K+5+[j=2]$. For zero early exports use $N$.
3. **Initial parking supply from farther right.** Preserve the loan. The early count is $a+c+m$. Type $B$ costs at most $W_A(a+c)+S_B+5+[j=2]$ apart from the loan, covered by I. For zero early exports, drop the loan and use $N$.

If a hole from $B$ took a detour via $y$ to a different parking branch, choose its own entrance instead. Future release depends only on depth one. This covers all sources.

## 7. Changing a certificate from $y$ to $x$

We prove $D(x)\le1+D(y)$. The extra unit pays for $x\to y$, leaving **no extra local budget**. Write $h,c$ for the outputs at $y$ and $j=\min(2,c)$. Starting with $N$ at $x$, we can deliver any $k$ holes of $A$ as late supplies at the cut beyond $y$ for their depth sum, or release them all with a sidestep at $y$. Initial holes in $B$ are already early. Vertex $y$ serves itself.

1. **Type $N$.** Keep the holes from $A$ late, upgrade those from $B$ to early and allow one late export from $y$ at unchanged cost.
2. **Type $P$.** If the parking branch is $A$ and enough early exports lie outside it, go straight, using all of $B$ early. When $c<2$, omit one hole from $A$ to cover the one-unit discount. Otherwise, in all remaining cases at least one selection comes from $B$. Sidestep at $y$ using that hole directly at its own entrance. The other $L-1=h+(c-2)^+$ supplies are early, with $j$ additional late supplies. The extra cost is $2-1+[j=2]=2-e(c)$.
3. **Type $T$.** For several contributing branches use the $P$ argument. If all selections lie in $B$, go straight and use them early. If all lie in $A$, sidestep at $y$ and redirect the initial forward hole required at $z$ to the parking neighbor. The sidestep releases all $L$ holes from $A$. Send one to $z$ and use the remaining $L-1$ early. For the original source $w$, $\operatorname{dist}(w,y)=\operatorname{dist}(w,z)+1$. The extra distance to $y$, delivery to the neighbor, replenishment of $z$, sidestep and reuse cost $1+1+1+2+[j=2]=6-e(c)$ in total. This exchange handles the six-vertex counterexample from Section 1.
4. **Type $B$.** Sidestep at $y$ using the borrowed hole for parking. All $h+(c-2)^+$ selected holes become early, with $j$ late exports. The loan's distance to $y$ is unchanged. The extra $2+1+[j=2]$ fits the budget.
5. **Type $D_l$.** For a retreat in $A$, apply III. Treat $c=0$ as $c=1$ if needed, since the first late export at the start is free. For a retreat in $B$, take $h+(c-1)^+$ holes directly, covered by (3). Independent extra late exports from other branches stay late in $A$ or become early in $B$.
6. **Type $E_l$.** For a retreat in $B$, take the required $h+(c-1)^+$ directly by (3). In $A$, apply III to the inner $D_l^A(1,1+h+(c-2)^+)$. At $y$, use the sole early export to supply the parking neighbor, releasing the $h+(c-2)^+$ late exports from $A$. Add $j$ new late exports. This costs exactly the allowed $3+[j=2]$ extra.

Together with Section 4 this establishes both directions for every move. Telescoping as in Section 1 gives equality between minimum certificate cost and shortest physical distance.

## 8. From matchings to the program

Project every vertex to its nearest path vertex. Its depth is the distance to that projection. For local direct parking, choose the entrance of the supplying branch and pay depth minus one. Other parking supplies pay an extra unit. Enumerate both options. Among direct local supplies take the shallowest positive depth, since swapping with another local supply cannot raise cost.

At a cut, $f$ counts unmet demands for future initial holes, $h$ counts committed early supplies and $c$ counts supplies waiting for a sidestep. Charge $f+h+c$ per edge and add the robot's $d$ forward steps separately. The function `initial(false)` includes $N,P,D_l,E_l$ and also $B$ with $f=1$. The function `initial(true)` implements $T$, reserving the demand at $v_1$ itself for a forward initial supply.

Each path vertex demands one hole. A sidestep demands another unless paid directly. Use available early supplies first and add any deficit to $f$. Only now does a sidestep add the old $c$ to $h$ and reset $c$. Choose the $k$ shallowest remaining local initial holes, pay their depth sum and update simultaneously

$$(f,h)\leftarrow\big((f-k)^+,h+(k-f)^+\big).$$

Finally add any reserved path and parking holes to $c$. Keeping both costs one extra to leave the parking branch. All three counts must end at zero.

Three exchanges justify using just these counts.

1. If a committed early supply skips the current demand for a later one while a right-side initial hole serves the current demand, exchange the assignments. Path distance cannot increase and the depth terms are unchanged. Handle direct parking first and exclude the reserved demand of $T$. Early supplies can be relabeled freely.
2. Use local initial holes for outstanding left demands first. If a farther initial supply served such a demand while a local supply traveled farther right, exchanging them cannot increase distance. Every outstanding demand accepts future initial supplies. Previously used holes released later cannot serve it. The individual demand locations therefore need no further bookkeeping.
3. Between sidesteps all late supplies share a release time. If an earlier position was reserved and a later straight vertex skipped, reserve the later one instead. This shortens transport. Apply the exchange to the whole plan, omitting the earlier reservation from the start. Every starting type permits fewer late exports without a price increase. At a single projection reserve the path vertex before its parking neighbor. This gives the rule that a straight step with $c>0$ must reserve one more hole.

Apply the first two exchanges left to right, then move late selections to a suffix of each run. This changes costs and counts only before the common release, leaving the later assignments intact. Unused supplies need never be committed. Conversely, fill in the counted assignments in demand order and execute them by Section 2. Early upgrades used in the comparisons can always wait until the original time of use.

For the implementation of the compressed layers, continue with [Section 5 of the guide](guide.md#5-compressing-the-state-space).
