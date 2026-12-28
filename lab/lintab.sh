# lintab.sh TREE SCRIPT...: a table's program (the C between the heredoc marks of a mac*.sh) against TREE, a folder or main.
T=$1; shift; O=$(mktemp -d); mkdir $O/o; R=$PWD
if [ $T = main ]; then git -C $R archive origin/main src include | tar x -C $O; T=$O; fi
F="clang-20 -std=gnu23 -O2 -w -ffp-contract=off -D_GNU_SOURCE -mavx2 -mfma -I$T/include -I$T/src"
(cd $O/o; ls $T/src/*.c | xargs -P4 -n6 $F -c)
for s in "$@"; do sed -n '/<<"EOFC"/,/^EOFC/p' $s | sed '1d;$d' > $O/s.c; $F $O/s.c $O/o/*.o -lm -lpthread -o $O/x && echo "== $(basename $s)" && $O/x; done; rm -rf $O
