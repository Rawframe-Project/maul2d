# varb.py TREE: a dynamic target that is not free goes all its way, and takes along a free bullet no heavier than it.
import sys
f=sys.argv[1]+"/src/crossing.c"; s=open(f,encoding="utf-8").read()
def one(a,b):
    global s
    assert s.count(a)==1,(s.count(a),a); s=s.replace(a,b)
one("static bool IsMet(const m2World* world, int32_t body)\n{\n    return world->bodies.types[body] == (uint8_t)m2_kinematicBody || FliesFree(world, body);",
"""static bool IsMet(const m2World* world, int32_t bullet, int32_t body)
{
    int8_t mine = world->bodies.dominances[bullet];
    int8_t theirs = world->bodies.dominances[body];
    return world->bodies.types[body] == (uint8_t)m2_kinematicBody || FliesFree(world, body) || theirs > mine ||
           (theirs == mine && world->bodies.invMass[body] <= world->bodies.invMass[bullet]);""")
one("IsMet(world, other)","IsMet(world, bullet, other)"); one("IsMet(world, world->shapes.shapeBody[shape])","IsMet(world, bullet, world->shapes.shapeBody[shape])")
one("if (world->bodies.types[m->target] != (uint8_t)m2_dynamicBody || theirs > mine)","if (world->bodies.types[m->target] != (uint8_t)m2_dynamicBody || theirs > mine || !FliesFree(world, m->target))")
one("bool waits = world->bodies.types[c.m.target] == (uint8_t)m2_dynamicBody;","bool waits = world->bodies.types[c.m.target] == (uint8_t)m2_dynamicBody && FliesFree(world, c.m.target);")
one("else if (world->bodies.types[target] == (uint8_t)m2_dynamicBody)","else if (world->bodies.types[target] == (uint8_t)m2_dynamicBody && FliesFree(world, target))")
open(f,"w",encoding="utf-8",newline="\n").write(s)
