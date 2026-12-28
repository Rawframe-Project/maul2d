# linmut.sh: macmut.sh on this PC; arguments are the muc files.
for m in "$@"; do (. $m
S=$PWD; F="clang-20 -std=gnu23 -D_GNU_SOURCE -mavx2 -mfma -O2 -w -ffp-contract=off"; W=$(mktemp -d); mkdir -p $W/o; cd $W; cp -r $S/src $S/include $S/test $S/bench .
for f in src/*.c; do echo $f; done | xargs -P4 -I{} sh -c "$F -Iinclude -Isrc -c {} -o o/\$(basename {} .c).o"
$F -Iinclude -Isrc -Itest -c bench/scenes.c -o sc.o; for t in $TT golden; do $F -Iinclude -Isrc -Itest -c test/test_$t.c -o t_$t.o & done; wait; for t in $TT golden; do [ -f t_$t.o ] || { echo "== test_$t DOES NOT COMPILE"; exit 1; }; done
one() { d=$W/m$1; mkdir $d; cp -r src o $d/; python3 - "$d" "$2" <<'P' || { echo "== $2: NOT APPLIED"; exit; }
import sys,os
d,l=sys.argv[1:]; n,f,a,b=l.split('@',3); a=a.encode().decode('unicode_escape'); b=b.encode().decode('unicode_escape')
s=open(d+'/src/'+f).read(); assert s.count(a)>=1; open(d+'/src/'+f,'w').write(s.replace(a,b,1))
P
f=$(echo "$2" | cut -d'@' -f2); case $f in *.h) fs=$(cd $d/src; ls *.c);; *) fs=$f;; esac; bad=0; for x in $fs; do $F -Iinclude -I$d/src -c $d/src/$x -o $d/o/${x%.c}.o || bad=1; done; [ $bad = 0 ] || { echo "== $2: NO BUILD"; exit; }; r=""
for t in $TT; do clang-20 t_$t.o $d/o/*.o -lm -lpthread -o $d/$t && { $d/$t >/dev/null 2>&1 || r="$r $t"; }; done
clang-20 t_golden.o sc.o $d/o/*.o -lm -lpthread -o $d/g && { $d/g | grep -E '^M2_[A-Z0-9_]+_HASH=' | diff -q - $S/test/hashes.txt >/dev/null || r="$r golden"; }; echo "== $(echo "$2" | cut -d'@' -f1): noticed by:${r:- NOBODY}"; }
i=0; echo "$MUTS" | { while IFS= read -r l; do [ -n "$l" ] || continue; i=$((i+1)); (one $i "$l") & [ $((i%6)) = 0 ] && wait; done; wait; }
rm -rf $W
) | grep '==' > /tmp/mut_$$; echo "$(basename $m) $(grep -c 'by: [a-z]' /tmp/mut_$$) noticed"; grep 'NOBODY\|NO BUILD\|NOT\|COMP' /tmp/mut_$$ | cut -c1-200; rm /tmp/mut_$$; done
