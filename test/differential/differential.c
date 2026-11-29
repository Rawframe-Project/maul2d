// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Steps the same scenes in Maul2D and in Box2D v3 and compares what each
// measures. Every measure has a tolerance: the two solvers share a design
// (soft steps, substeps, relax passes, restitution after them), so the
// same scene should come out within it. A measure past its tolerance
// fails unless s_allowed lists it with the reason the two differ, and a
// listed measure that comes back within its tolerance fails too, so the
// list never outlives a difference.

#include "diff.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

enum
{
    MAX_MEASURES = 4
};

typedef struct Measure
{
    const char* name;
    double tolerance; // the largest |maul2d - box2d| that counts as the same
} Measure;

typedef struct Scene
{
    const char* name;
    void (*run)(const DiffBackend* b, double* out);
    Measure measures[MAX_MEASURES];
} Scene;

// A difference past its tolerance, kept with its reason.
typedef struct Allowed
{
    const char* scene;
    const char* measure;
    const char* reason;
} Allowed;

static const Allowed s_allowed[] = {
    {"fast_body", "passed the wall",
     "Maul2D sweeps only bullets; Box2D sweeps every fast dynamic body against statics (#380)"},
    {"fast_body", "x at 1 s", "the same: the ball Box2D stops flies on in Maul2D (#380)"},
    {"fast_body", "speed at 1 s", "the same: the ball Box2D stops flies on in Maul2D (#380)"},
    {"sensor", "step of the end",
     "Maul2D counts a sensor pair within the speculative 0.02 m as inside, from the positions "
     "before the solve; Box2D tests the exact distance after it (#379)"},
};

static const DiffMaterial kMaterial = {0.6f, 0.0f, false};

// A static floor whose top is the line y = 0.
static void AddFloor(const DiffBackend* b, float friction)
{
    int floor = b->addBody(&(DiffBodyDef){DIFF_STATIC, 0.0f, -0.5f, 0.0f, 0.0f, 1.0f, false});
    DiffMaterial m = kMaterial;
    m.friction = friction;
    b->addBox(floor, 20.0f, 0.5f, &m);
}

static void StepTimes(const DiffBackend* b, int count)
{
    for (int i = 0; i < count; ++i)
    {
        b->step();
    }
}

// Ten rows of 0.5 m boxes. Measures the top box's height and the largest
// sideways drift of any box after 2 s, and the step every box sleeps by.
static void RunPyramid(const DiffBackend* b, double* out)
{
    enum
    {
        ROWS = 10,
        LIMIT = 1200
    };
    AddFloor(b, 0.6f);
    int first = -1;
    float startX[DIFF_MAX_BODIES];
    for (int row = 0; row < ROWS; ++row)
    {
        int count = ROWS - row;
        for (int i = 0; i < count; ++i)
        {
            float x = 0.5f * ((float)i - 0.5f * (float)(count - 1));
            int box = b->addBody(&(DiffBodyDef){DIFF_DYNAMIC, x, 0.25f + 0.5f * (float)row, 0.0f,
                                                0.0f, 1.0f, false});
            b->addBox(box, 0.25f, 0.25f, &kMaterial);
            startX[box] = x;
            first = first < 0 ? box : first;
        }
    }
    int last = first + ROWS * (ROWS + 1) / 2 - 1;
    out[2] = LIMIT;
    bool asleep = false;
    for (int step = 1; step <= LIMIT && !(asleep && step > 120); ++step)
    {
        b->step();
        bool awake = false;
        double drift = 0.0;
        for (int box = first; box <= last; ++box)
        {
            DiffBodyState s = b->getState(box);
            awake = awake || s.awake;
            drift = fmax(drift, fabs(s.x - (double)startX[box]));
        }
        if (step == 120)
        {
            out[0] = b->getState(last).y;
            out[1] = drift;
        }
        if (!awake && !asleep)
        {
            out[2] = step;
            asleep = true;
        }
    }
}

// A 0.1 m ball 1 m below a static anchor on a distance spring of 2 Hz and
// damping ratio 1, at rest length when let go. It settles g / w^2 = 0.063
// m below, with no overshoot.
static void RunDistanceSpring(const DiffBackend* b, double* out)
{
    int anchor = b->addBody(&(DiffBodyDef){DIFF_STATIC, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, false});
    int ball = b->addBody(&(DiffBodyDef){DIFF_DYNAMIC, 0.0f, -1.0f, 0.0f, 0.0f, 1.0f, false});
    b->addCircle(ball, 0.1f, &kMaterial);
    b->addDistanceSpring(anchor, ball, 2.0f, 1.0f);
    double lowest = 0.0;
    for (int step = 1; step <= 240; ++step)
    {
        b->step();
        double y = b->getState(ball).y;
        lowest = fmin(lowest, y);
        if (step == 15)
        {
            out[0] = y;
        }
    }
    out[1] = b->getState(ball).y;
    out[2] = lowest;
}

// A 0.1 m ball on a revolute joint 1 m from its static pivot, let go level
// with it. Measures the step it first swings under the pivot, its height
// after 1 s and how far the pin stretches.
static void RunPendulum(const DiffBackend* b, double* out)
{
    int pivot = b->addBody(&(DiffBodyDef){DIFF_STATIC, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, false});
    int ball = b->addBody(&(DiffBodyDef){DIFF_DYNAMIC, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f, false});
    b->addCircle(ball, 0.1f, &kMaterial);
    b->addRevolute(pivot, ball, 0.0f, 0.0f, 0.0f, 0.0f);
    out[0] = -1.0;
    double stretch = 0.0;
    for (int step = 1; step <= 60; ++step)
    {
        b->step();
        DiffBodyState s = b->getState(ball);
        if (out[0] < 0.0 && s.x <= 0.0)
        {
            out[0] = step;
        }
        stretch = fmax(stretch, fabs(sqrt(s.x * s.x + s.y * s.y) - 1.0));
    }
    out[1] = b->getState(ball).y;
    out[2] = stretch;
}

// A 1 m by 0.2 m deck on a vertical prismatic joint to a static base, with
// a spring of 2 Hz and damping ratio 1 toward where it started. It settles
// 0.063 m below.
static void RunPrismaticSpring(const DiffBackend* b, double* out)
{
    int base = b->addBody(&(DiffBodyDef){DIFF_STATIC, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, false});
    int deck = b->addBody(&(DiffBodyDef){DIFF_DYNAMIC, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, false});
    b->addBox(deck, 0.5f, 0.1f, &kMaterial);
    b->addPrismaticSpring(base, deck, 0.0f, 1.0f, 2.0f, 1.0f);
    double lowest = 0.0;
    for (int step = 1; step <= 240; ++step)
    {
        b->step();
        double y = b->getState(deck).y;
        lowest = fmin(lowest, y);
        if (step == 15)
        {
            out[0] = y;
        }
    }
    out[1] = b->getState(deck).y;
    out[2] = lowest;
}

// A 0.5 m wheel pinned at its center, its motor at 2 rad/s on a torque
// budget of 0.1 N m: about 1 rad/s^2, so it takes some 2 s to reach speed.
static void RunMotor(const DiffBackend* b, double* out)
{
    int base = b->addBody(&(DiffBodyDef){DIFF_STATIC, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, false});
    int wheel = b->addBody(&(DiffBodyDef){DIFF_DYNAMIC, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, false});
    b->addCircle(wheel, 0.5f, &kMaterial);
    b->addRevolute(base, wheel, 0.0f, 0.0f, 2.0f, 0.1f);
    out[2] = -1.0;
    for (int step = 1; step <= 240; ++step)
    {
        b->step();
        DiffBodyState s = b->getState(wheel);
        if (step == 30)
        {
            out[0] = s.w;
        }
        if (step == 60)
        {
            out[1] = s.angle;
        }
        if (out[2] < 0.0 && s.w >= 0.99 * 2.0)
        {
            out[2] = step;
        }
    }
}

// A 0.25 m ball of restitution 0.5 dropped from 2 m onto the floor: it
// lands at about 5.9 m/s and should rise again to about 0.69 m.
static void RunBounce(const DiffBackend* b, double* out)
{
    AddFloor(b, 0.6f);
    int ball = b->addBody(&(DiffBodyDef){DIFF_DYNAMIC, 0.0f, 2.0f, 0.0f, 0.0f, 1.0f, false});
    DiffMaterial m = kMaterial;
    m.restitution = 0.5f;
    b->addCircle(ball, 0.25f, &m);
    out[0] = -1.0;
    out[1] = 0.0;
    bool rising = false;
    for (int step = 1; step <= 180; ++step)
    {
        b->step();
        DiffBodyState s = b->getState(ball);
        if (out[0] < 0.0 && s.vy > 0.0)
        {
            out[0] = step;
            rising = true;
        }
        if (rising)
        {
            out[1] = fmax(out[1], s.y);
            rising = s.vy > 0.0;
        }
    }
    out[2] = b->getState(ball).y;
}

// A 0.5 m box sliding at 5 m/s along the floor, both at friction 0.5: it
// should stop v^2 / (2 mu g) = 2.5 m on.
static void RunSlide(const DiffBackend* b, double* out)
{
    AddFloor(b, 0.5f);
    int box = b->addBody(&(DiffBodyDef){DIFF_DYNAMIC, 0.0f, 0.25f, 5.0f, 0.0f, 1.0f, false});
    DiffMaterial m = kMaterial;
    m.friction = 0.5f;
    b->addBox(box, 0.25f, 0.25f, &m);
    out[1] = -1.0;
    for (int step = 1; step <= 180; ++step)
    {
        b->step();
        DiffBodyState s = b->getState(box);
        if (out[1] < 0.0 && fabs(s.vx) < 0.01)
        {
            out[1] = step;
        }
    }
    DiffBodyState s = b->getState(box);
    out[0] = s.x;
    out[2] = s.angle;
}

// A 0.05 m ball at 300 m/s, gravity off, toward a 0.04 m static wall 7.5 m
// away: 5 m a step, so a discrete step lands on either side and only a
// sweep stops it. Measures whether it got past, where it ended up and its
// speed after 1 s.
static void RunWall(const DiffBackend* b, double* out, bool bullet)
{
    int wall = b->addBody(&(DiffBodyDef){DIFF_STATIC, 5.0f, 0.0f, 0.0f, 0.0f, 1.0f, false});
    b->addBox(wall, 0.02f, 1.0f, &kMaterial);
    int ball = b->addBody(&(DiffBodyDef){DIFF_DYNAMIC, -2.5f, 0.0f, 300.0f, 0.0f, 0.0f, bullet});
    b->addCircle(ball, 0.05f, &kMaterial);
    StepTimes(b, 60);
    DiffBodyState s = b->getState(ball);
    out[0] = s.x > 5.0 ? 1.0 : 0.0;
    out[1] = s.x;
    out[2] = s.vx;
}

static void RunBullet(const DiffBackend* b, double* out)
{
    RunWall(b, out, true);
}

static void RunFastBody(const DiffBackend* b, double* out)
{
    RunWall(b, out, false);
}

// A 0.1 m ball falling from 3 m through a static 2 m by 0.5 m sensor. Its
// edge reaches the sensor's top at about 0.73 s (step 44) and leaves the
// bottom at about 0.82 s (step 50).
static void RunSensor(const DiffBackend* b, double* out)
{
    int sensor = b->addBody(&(DiffBodyDef){DIFF_STATIC, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, false});
    DiffMaterial m = kMaterial;
    m.sensor = true;
    b->addBox(sensor, 1.0f, 0.25f, &m);
    int ball = b->addBody(&(DiffBodyDef){DIFF_DYNAMIC, 0.0f, 3.0f, 0.0f, 0.0f, 1.0f, false});
    b->addCircle(ball, 0.1f, &kMaterial);
    out[0] = 0.0;
    out[1] = 0.0;
    out[2] = -1.0;
    out[3] = -1.0;
    for (int step = 1; step <= 90; ++step)
    {
        b->step();
        int begins = 0;
        int ends = 0;
        b->sensorEvents(&begins, &ends);
        out[0] += begins;
        out[1] += ends;
        if (out[2] < 0.0 && begins > 0)
        {
            out[2] = step;
        }
        if (out[3] < 0.0 && ends > 0)
        {
            out[3] = step;
        }
    }
}

// Lengths in meters, speeds in m/s and rad/s, angles in radians, steps of
// 1/60 s. The step tolerances allow a step either way.
static const Scene s_scenes[] = {
    {"pyramid",
     RunPyramid,
     {{"top box height at 2 s", 0.005}, {"largest drift at 2 s", 0.005}, {"step all asleep", 1.0}}},
    {"distance_spring",
     RunDistanceSpring,
     {{"height at 0.25 s", 0.002}, {"height at 4 s", 0.002}, {"lowest height", 0.002}}},
    {"pendulum",
     RunPendulum,
     {{"step under the pivot", 1.0}, {"height at 1 s", 0.01}, {"largest pin stretch", 0.002}}},
    {"prismatic_spring",
     RunPrismaticSpring,
     {{"height at 0.25 s", 0.002}, {"height at 4 s", 0.002}, {"lowest height", 0.002}}},
    {"motor",
     RunMotor,
     {{"speed at 0.5 s", 0.01}, {"angle at 1 s", 0.01}, {"step at 99% speed", 1.0}}},
    {"bounce",
     RunBounce,
     {{"step of the bounce", 1.0}, {"apex after the bounce", 0.01}, {"height at 3 s", 0.002}}},
    {"slide", RunSlide, {{"rest x", 0.01}, {"step it stops", 1.0}, {"angle at 3 s", 0.001}}},
    {"bullet", RunBullet, {{"passed the wall", 0.0}, {"x at 1 s", 0.01}, {"speed at 1 s", 0.01}}},
    {"fast_body",
     RunFastBody,
     {{"passed the wall", 0.0}, {"x at 1 s", 0.01}, {"speed at 1 s", 0.01}}},
    {"sensor",
     RunSensor,
     {{"begin events", 0.0},
      {"end events", 0.0},
      {"step of the begin", 1.0},
      {"step of the end", 1.0}}},
};

static const Allowed* FindAllowed(const char* scene, const char* measure)
{
    for (size_t i = 0; i < sizeof s_allowed / sizeof s_allowed[0]; ++i)
    {
        const Allowed* a = &s_allowed[i];
        if (strcmp(a->scene, scene) == 0 && strcmp(a->measure, measure) == 0)
        {
            return a;
        }
    }
    return NULL;
}

static void RunScene(const DiffBackend* b, const Scene* scene, double* out)
{
    for (int i = 0; i < MAX_MEASURES; ++i)
    {
        out[i] = 0.0;
    }
    DiffWorldConfig config = {1, true};
    b->createWorld(&config);
    scene->run(b, out);
    b->destroyWorld();
}

// Compares one scene and prints a line per measure; returns its failures.
static int CompareScene(const Scene* scene)
{
    double maul[MAX_MEASURES];
    double box2d[MAX_MEASURES];
    RunScene(&g_diffMaul, scene, maul);
    RunScene(&g_diffBox2D, scene, box2d);
    int failures = 0;
    for (int i = 0; i < MAX_MEASURES && scene->measures[i].name != NULL; ++i)
    {
        const Measure* m = &scene->measures[i];
        double gap = fabs(maul[i] - box2d[i]);
        bool same = gap <= m->tolerance;
        const Allowed* allowed = FindAllowed(scene->name, m->name);
        const char* verdict = "same";
        if (!same && allowed != NULL)
        {
            verdict = "allowed";
        }
        else if (!same)
        {
            verdict = "DIFFERS";
            failures += 1;
        }
        else if (allowed != NULL)
        {
            verdict = "SAME BUT ALLOWED";
            failures += 1;
        }
        (void)printf("%-17s %-24s maul2d %12.6f  box2d %12.6f  gap %10.6f (tolerance %g)  %s\n",
                     scene->name, m->name, maul[i], box2d[i], gap, m->tolerance, verdict);
        if (allowed != NULL && !same)
        {
            (void)printf("    allowed: %s\n", allowed->reason);
        }
        else if (allowed != NULL)
        {
            (void)printf("    within tolerance now: remove it from s_allowed\n");
        }
    }
    return failures;
}

// Counts the entries of s_allowed that name no scene's measure, which
// would otherwise sit there unchecked.
static int CountStrayAllowed(void)
{
    int stray = 0;
    for (size_t i = 0; i < sizeof s_allowed / sizeof s_allowed[0]; ++i)
    {
        bool found = false;
        for (size_t k = 0; k < sizeof s_scenes / sizeof s_scenes[0]; ++k)
        {
            for (int m = 0; m < MAX_MEASURES && s_scenes[k].measures[m].name != NULL; ++m)
            {
                found = found || (strcmp(s_allowed[i].scene, s_scenes[k].name) == 0 &&
                                  strcmp(s_allowed[i].measure, s_scenes[k].measures[m].name) == 0);
            }
        }
        if (!found)
        {
            (void)printf("s_allowed names no measure: %s / %s\n", s_allowed[i].scene,
                         s_allowed[i].measure);
            stray += 1;
        }
    }
    return stray;
}

int main(void)
{
    int failures = CountStrayAllowed();
    for (size_t i = 0; i < sizeof s_scenes / sizeof s_scenes[0]; ++i)
    {
        failures += CompareScene(&s_scenes[i]);
    }
    if (failures != 0)
    {
        (void)printf("%d measure(s) differ from Box2D without a reason in s_allowed\n", failures);
        return 1;
    }
    (void)printf("every measure matches Box2D or has its reason\n");
    return 0;
}
