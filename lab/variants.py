# variants.py TREE small|looks|count...: changes a copy of the tree. small: only the bullet is ever placed otherwise. looks: 64 looks for the first
# meeting. count: counts in g_ranOut how often they run out.
import sys
f=sys.argv[1]+"/src/crossing.c"; s=open(f,encoding="utf-8").read()
def one(a,b):
    global s
    assert s.count(a)==1,(s.count(a),a); s=s.replace(a,b)
for v in sys.argv[2:]:
    if v=="small":
        one("(uint8_t)m2_dynamicBody || FliesFree(world, body) ||\n           theirs > mine","(uint8_t)m2_dynamicBody ||\n           theirs > mine")
        one("return world->bodies.types[body] == (uint8_t)m2_dynamicBody && FliesFree(world, body);","return false;")
    if v=="looks":
        i=s.index("static float MeetsAt("); s=s[:i]+s[i:].replace("iter < M2_TOI_ITERATIONS","iter < 64",1)
    if v=="count":
        i=s.index("static float MeetsAt("); j=s.index("    return 1.0f;\n}\n",s.index("for (int32_t iter",i)); s=s[:i]+"int g_ranOut;\n"+s[i:j]+"    ++g_ranOut;\n"+s[j:]
open(f,"w",encoding="utf-8",newline="\n").write(s)
