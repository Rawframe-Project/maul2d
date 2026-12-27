# References

Published sources behind maul2d's algorithms. Most of the code is written
from these descriptions. Parts of some files follow the code of Box2D,
LiquidFun and Chipmunk2D instead, and
[where the code comes from](overview.md#where-the-code-comes-from) lists
them. The public API's shape follows Box2D v3's: many names are Box2D's
with another prefix.

## Elementary functions

- W. J. Cody and W. Waite, *Software Manual for the Elementary
  Functions*, Prentice-Hall, 1980. Argument reduction with a constant
  split into a high part exact in the working precision and a low
  correction; used for the reduction of angles to [-pi/4, pi/4] before
  the sine and cosine series.
- M. Abramowitz and I. A. Stegun, *Handbook of Mathematical Functions*,
  1964, sections 4.3 and 4.4: the Taylor series of sine, cosine and
  arctangent, and the addition formula for the arctangent that moves
  its argument toward zero (atan(a) = pi/6 + atan((sqrt(3) a - 1) /
  (a + sqrt(3)))).

## Bounding volume hierarchies

- J. Goldsmith and J. Salmon, "Automatic Creation of Object Hierarchies
  for Ray Tracing", *IEEE Computer Graphics and Applications* 7(5),
  1987. Incremental insertion into a box hierarchy guided by surface
  area, where the cost of placing a box next to a node is the area of
  the new parent plus the growth of every ancestor; used by the
  broadphase tree to pick a leaf's sibling.
- G. M. Adelson-Velsky and E. M. Landis, "An Algorithm for the
  Organization of Information", *Soviet Mathematics Doklady* 3, 1962.
  Height-balanced binary trees kept balanced by single and double
  rotations; the broadphase tree keeps this rule so its depth, and the
  query stack, stay bounded.
- D. E. Knuth, *The Art of Computer Programming*, Vol. 3, 2nd ed.,
  Addison-Wesley, 1998, section 6.2.3: concatenation of balanced trees,
  which the tree uses when a leaf is paired with a taller subtree.
- E. G. Gilbert, D. W. Johnson and S. S. Keerthi, "A Fast Procedure
  for Computing the Distance Between Complex Objects in
  Three-Dimensional Space", *IEEE Journal on Robotics and Automation*
  4(2), 1988. Distance between convex sets through a simplex in their
  Minkowski difference that shrinks toward the origin.
- G. van den Bergen, "A Fast and Robust GJK Implementation for
  Collision Detection of Convex Objects", *Journal of Graphics Tools*
  4(2), 1999. The relative stopping rule for the distance iteration.
- B. Mirtich, *Impulse-based Dynamic Simulation of Rigid Body
  Systems*, PhD thesis, University of California, Berkeley, 1996.
  Conservative advancement: a moving shape advances by its gap over its
  approach speed until it touches; used by the shape casts.
- I. E. Sutherland and G. W. Hodgman, "Reentrant Polygon Clipping",
  *Communications of the ACM* 17(1), 1974. Clipping against half
  planes; the polygon manifold clips the incident edge to the
  reference face's side planes.
- C. Ericson, *Real-Time Collision Detection*, Morgan Kaufmann, 2005:
  the separating axis test (section 4.4 and chapter 5), closest points
  between segments (5.1.9) and the segment against box test (5.3.3); and
  two hierarchies of boxes walked against each other (6.3), by which the
  pair search goes. That it skips what did not move by marks above the
  moved leaves is an idea of Box2D v3.2 (E. Catto, 2026).
- M. Cyrus and J. Beck, "Generalized Two- and Three-Dimensional
  Clipping", *Computers and Graphics* 3(1), 1978. Clipping a line
  against a convex polygon face by face; used by the polygon ray cast.
- A. M. Andrew, "Another Efficient Algorithm for Convex Hulls in Two
  Dimensions", *Information Processing Letters* 9(5), 1979. The
  monotone chain hull.
- C. L. Lawson, "Software for C1 Surface Interpolation", in J. R. Rice
  (ed.), *Mathematical Software III*, Academic Press, 1977. The local
  optimization that flips the diagonal of a convex quad when the flip
  raises the worse of its two triangles; the outline decomposition uses
  it with twice the area over the longest edge squared in place of the
  smallest angle.
- J. Steiner's formula for parallel bodies: a convex region swollen by
  a radius r gains its perimeter times r plus a disc of radius r. The
  mass of rounded polygons and capsules follows this decomposition
  into the core, one rectangle per edge and one circular sector per
  corner, each part's centroid and second moment taken in closed form
  (for example from the tables in F. P. Beer and E. R. Johnston,
  *Vector Mechanics for Engineers: Statics*).

## Constraint solving

- E. Catto, "Iterative Dynamics with Temporal Coherence", Game
  Developers Conference, 2005. Sequential impulses: each constraint row
  applies the impulse that meets its velocity target, clamped on the
  accumulated impulse rather than the increment, and last step's
  accumulated impulses warm start the next.
- R. L. Smith, *Open Dynamics Engine User Guide*, 2006, the section on
  soft constraints: error reduction (ERP) and constraint force mixing
  (CFM) from a spring and damper under implicit integration. The
  soft rows are this relation written in frequency and damping ratio on
  the row's effective mass (see m2MakeSoft for the derivation).
- M. Macklin, K. Storey, M. Lu, P. Terdiman, N. Chentanez, S. Jeschke
  and M. Müller, "Small Steps in Physics Simulation", Symposium on
  Computer Animation, 2019. Many substeps with one solver pass each
  instead of one step with many iterations.
- R. Tonge, "Solving Rigid Body Contacts", Game Developers Conference,
  2012. Graph coloring so that constraints of one color touch disjoint
  bodies, and lanes of such constraints solved together in SIMD.
- E. Catto, "Solver2D", 2024 (blog post and companion code study). The
  soft step schedule compared there against other solvers: per substep
  a warm start, a biased pass with soft constraints, integration, and
  an unbiased relax pass, with restitution after the substeps.
- E. Catto, Box2D v3.2, 2026, contact recycling (`physics_world.c`, whose
  comment asks to be cited): while two shapes have moved little against
  each other, a contact goes on with its normal and anchors and only its
  separation is brought up to date. maul2d keeps the normal by a tighter
  turn than the arms, and by a tenth of the distance.
- L. Euler, *Methodus inveniendi lineas curvas*, 1744, appendix on
  elastic curves; and S. P. Timoshenko and J. M. Gere, *Theory of Elastic
  Stability*, McGraw-Hill, 1961: the buckling of a column under its own
  weight, at 7.84 times its bending stiffness over the square of its
  height, which foretells how high a column of boxes on soft contacts
  stands.
- M. P. Allen and D. J. Tildesley, *Computer Simulation of Liquids*,
  Oxford, 1987. Cell lists: space cut into cells one interaction range
  wide, each cell paired with itself and half of its neighbors so that
  every pair is visited once (maul2d's particle neighbor pass).
- S. Clavet, P. Beaudoin and P. Poulin, "Particle-based Viscoelastic
  Fluid Simulation", Symposium on Computer Animation, 2005. Double
  density relaxation: a density and a near density from the kernels
  (1 - r/h)^2 and (1 - r/h)^3, pressure above a rest density, near
  pressure against clustering, and approach viscosity linear and
  quadratic in the approach speed. maul2d applies it to velocities.
- J. J. Monaghan, "On the Problem of Penetration in Particle Methods",
  *Journal of Computational Physics* 82(1), 1989. XSPH: particles pulled
  toward their neighbors' velocities, maul2d's shear viscosity.
- M. Müller, B. Heidelberger, M. Teschner and M. Gross, "Meshless
  Deformations Based on Shape Matching", SIGGRAPH, 2005. The best-fit
  rotation of rest offsets onto current ones, used per triad of an
  elastic particle group.
