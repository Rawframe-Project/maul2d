# three.sh PROGRAM: main and the tree here.
L=$PWD/lab; git config --global --add safe.directory "$PWD"; p=$1; C=$(mktemp -d); cp -r src include $C; python3 $L/variants.py $C count || exit 1
if [ $p = linground ]; then bash $L/lintab.sh main $L/$p.sh > /tmp/m.txt 2>&1 & bash $L/lintab.sh $C $L/$p.sh > /tmp/v.txt 2>&1 & wait; python3 $L/tab.py /tmp/m.txt /tmp/v.txt; exit; fi
(timeout 1500 bash $L/lintab.sh main $L/$p.sh > /tmp/t_1main.txt 2>&1) & (timeout 1500 bash $L/lintab.sh $C $L/$p.sh > /tmp/t_3kinematic.txt 2>&1) & wait; for f in /tmp/t_*.txt; do echo "##### $f"; cat $f; done
