import sys
def form(a,x,p=-1):
 return '('+''.join(sorted(form(a,y,x) for y in a[x] if y!=p))+')'
trees=[[]]
for n in range(2,int(sys.argv[1])+1):
 new={}
 for t in trees:
  for x in range(n-1):
   a=[[] for i in range(n)]
   for i,y in enumerate(t+[x],1):a[i].append(y);a[y].append(i)
   new[min(form(a,i) for i in range(n))]=t+[x]
 trees=list(new.values())
 for t in trees:print(n,*t)
