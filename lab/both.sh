# both.sh PROGRAM: on main and here, side by side.
L=$PWD/lab; git config --global --add safe.directory "$PWD"; p=$1
bash $L/lintab.sh main $L/$p.sh > /tmp/b_main.txt 2>&1 & bash $L/lintab.sh $PWD $L/$p.sh > /tmp/b_now.txt 2>&1 & wait; echo "##### main $p"; cat /tmp/b_main.txt; echo "##### now $p"; cat /tmp/b_now.txt
