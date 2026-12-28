# three.sh PROGRAM: main, the request's head (free on both sides), and the tree here.
L=$PWD/lab; git config --global --add safe.directory "$PWD"; p=$1; H=$(mktemp -d); git archive origin/bullet-sweep src include | tar x -C $H
(bash $L/lintab.sh main $L/$p.sh > /tmp/t_1main.txt 2>&1) & (bash $L/lintab.sh $H $L/$p.sh > /tmp/t_2head.txt 2>&1) & (bash $L/lintab.sh $PWD $L/$p.sh > /tmp/t_3tree.txt 2>&1) & wait; for f in /tmp/t_*.txt; do echo "##### $f"; cat $f; done
