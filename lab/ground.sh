L=$PWD/lab; git config --global --add safe.directory "$PWD"
bash $L/lintab.sh main $L/linground.sh > /tmp/g_main.txt 2>&1 & bash $L/lintab.sh $PWD $L/linground.sh > /tmp/g_now.txt 2>&1 & wait
python3 $L/tab.py /tmp/g_main.txt /tmp/g_now.txt; grep -m3 error /tmp/g_*.txt; grep -c through /tmp/g_now.txt
