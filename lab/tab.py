import re,sys
def g(n): return {re.sub(r'\s+',' ',l.split(':')[0]):tuple(int(v) for v in re.search(r'in *(\d+) through *(\d+)',l).groups()) for l in open(n) if ' through ' in l}
m,d=g(sys.argv[1]),g(sys.argv[2]); kinds={}
for k in m:
    who='no bullet' if 'no bullet' in k else 'small is the bullet' if 'small bullet' in k else 'ball is the bullet'
    name=re.sub(r' (no bullet|small bullet|ball bullet) .*','',k); t=kinds.setdefault((name,who),[0,0,0,0])
    for i in (0,1): t[i]+=m[k][i]; t[2+i]+=d[k][i]
print('%-52s %-20s main in, through | now in, through (of 300)'%('ground','')); 
for (n,w),t in kinds.items():
    if w!='no bullet': print('%-52s %-20s %4d %4d | %4d %4d %s'%(n,w,*t,'WORSE' if t[2]+t[3]>t[0]+t[1]+9 or t[3]>t[1]+9 else ''))
print('sums', [sum(t[i] for (n,w),t in kinds.items() if w!='no bullet') for i in range(4)], 'rows that differ', sum(m[k]!=d[k] for k in m), 'of', len(m))
