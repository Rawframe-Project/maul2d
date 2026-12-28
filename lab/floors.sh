R=$PWD; O=$(mktemp -d); mkdir $O/m; git archive origin/main src include | tar x -C $O/m; mkdir $O/w; cp -r src include $O/w
python3 - $O <<'P'
import sys
s=open('test/test_bullets.c').read()
i=s.index("static void TestMovingFloorHoldsPressedBullet"); j=s.index("\n}\n",i)+3; t=s[i:j]
t=t.replace("i < 24 * PHASES","i < 24 * 100").replace('            CHECK(p.y > q.y || fabs(p.x - q.x) > 2.9, "it stays on top");\n','''            if (!(p.y > q.y || fabs(p.x - q.x) > 2.9)) { ++bad[i % 2][i / 2 % 3][i / 12 % 2][i % 5 ? 0 : 1]; break; }
''').replace("0.0f, true};\n        m2BodyId bullet","0.0f, s_flag};\n        m2BodyId bullet").replace("    uint32_t seed = 73;","    static int bad[2][3][2][2]; memset(bad, 0, sizeof bad); uint32_t seed = 73;").replace("k < 30","k < 60")
t=t[:t.rindex("}\n")]+'''    for (int c = 0; c < 2; ++c) { printf("bullet %d %s (sinks stands rises):", s_flag, c ? "chain" : "plate"); for (int f = 0; f < 2; ++f) for (int m = 0; m < 2; ++m) { printf("  ball %s x%d:", f ? "first" : "last", m ? 1000 : 10); for (int w = 0; w < 3; ++w) printf(" %d", bad[c][w][f][m]); } printf("\\n"); }
}
'''
k=s.index("typedef struct Shot"); head=s[:k].replace("#include \"sweep.h\"\n","").replace("#include \"world_internal.h\"\n","").replace("#include <math.h>","#include <math.h>\n#include <string.h>")
open(sys.argv[1]+'/t.c','w').write(head+"static bool s_flag;\n"+t+"int main(void)\n{\n    s_flag = false; TestMovingFloorHoldsPressedBullet(); s_flag = true; TestMovingFloorHoldsPressedBullet(); return 0;\n}\n")
P
for v in m w; do F="clang-20 -std=gnu23 -O2 -w -ffp-contract=off -D_GNU_SOURCE -mavx2 -mfma -I$O/$v/include -I$O/$v/src -I$R/test"; mkdir $O/$v/o; (cd $O/$v/o; ls $O/$v/src/*.c | xargs -P4 -n6 $F -c); $F $O/t.c $O/$v/o/*.o -lm -lpthread -o $O/$v/t 2>&1 | grep error; echo "== $([ $v = m ] && echo main || echo now)"; $O/$v/t; done; rm -r $O
