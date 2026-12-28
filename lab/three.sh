# three.sh PROGRAM: main, the tree here, its small form, and the tree with 64 looks.
L=$PWD/lab; git config --global --add safe.directory "$PWD"; p=$1; S=$(mktemp -d); N=$(mktemp -d); C=$(mktemp -d); for d in $S $N $C; do cp -r src include $d; done
python3 $L/variants.py $S small count && python3 $L/variants.py $N looks count && python3 $L/variants.py $C count || exit 1
if [ $p = linground ]; then for v in main $S; do bash $L/lintab.sh $v $L/$p.sh > /tmp/$(basename $v).txt 2>&1 & done; wait; python3 $L/tab.py /tmp/main.txt /tmp/$(basename $S).txt; exit; fi
(timeout 1500 bash $L/lintab.sh main $L/$p.sh > /tmp/t_1main.txt 2>&1) & (timeout 1500 bash $L/lintab.sh $C $L/$p.sh > /tmp/t_2full.txt 2>&1) & (timeout 1500 bash $L/lintab.sh $S $L/$p.sh > /tmp/t_3small.txt 2>&1) & (timeout 1500 bash $L/lintab.sh $N $L/$p.sh > /tmp/t_4looks.txt 2>&1) & wait; for f in /tmp/t_*.txt; do echo "##### $f"; cat $f; done
