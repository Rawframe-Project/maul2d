# variant.sh NAME PROGRAM...: the programs against a copy of the tree with one rule taken out, side by side.
N=$1; shift; L=$PWD/lab; T=$(mktemp -d); cp -r src include $T
tie='s/return goesOn == otherGoesOn ? shape < other : otherGoesOn;/return shape < other;/'
target='s/c->from + rest \* PushTowardTarget(world, c, pusher, whole)/1.0f/'
touch='s/if (goesOn && c.from > 0.0f)/if (goesOn)/'
asleep='s/^        minT = SweepTree(world, s, sweep, (int32_t)m2_dynamicBody, minT);//'
ownway='s/if (goesOn && c.from > 0.0f)/if (false)/'
case $N in base) E="";; four) E="$tie;$target;$touch;$asleep";; five) E="$tie;$target;$ownway;$asleep";; *) E="${!N}";; esac
[ -n "$E" ] && sed -i "$E" $T/src/carry.c $T/src/crossing.c $T/src/ccd.c; for f in carry crossing ccd; do diff -q src/$f.c $T/src/$f.c; done
for p in "$@"; do (case $p in macshots|machard) (cd $T; sed 's/clang -std=gnu2x/clang-20 -std=gnu23 -D_GNU_SOURCE/g' $L/$p.sh > /tmp/$p.sh; bash /tmp/$p.sh);; *) bash $L/lintab.sh $T $L/$p.sh;; esac) > /tmp/out_$p.txt 2>&1 & done; wait
for p in "$@"; do echo "##### $N $p"; cat /tmp/out_$p.txt; done
