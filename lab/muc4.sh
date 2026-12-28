TT="bullets"
MUTS='never marked@ccd.c@world->solver.bulletPressed[body] = 1;@
other side@ccd.c@(lower ? 1.0f : -1.0f);@(lower ? -1.0f : 1.0f);
only when lower@ccd.c@(!lower \u0026\u0026 world->bodies.types[bodyA] != (uint8_t)m2_staticBody))@!lower)
marks kept@ccd.c@memset(world->solver.bulletPressed, 0, (size_t)world->bodies.maxBodyIndex);@
not asked@solver.c@    if (w.bullets)@    if (false)'
