/*
 * SKYDROP 2: NIGHT SHIFT - a first-person rooftop courier game for the terminal.
 *
 * Build:  cc -O3 -ffast-math -o skydrop2 skydrop2.c -lm
 * Run:    ./skydrop2
 * Needs:  a terminal with the kitty keyboard protocol and 24-bit color
 *         (kitty, Ghostty, WezTerm, foot). Linux or macOS. Not inside tmux.
 */
#define _DEFAULT_SOURCE
#define _DARWIN_C_SOURCE
#include <math.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#define PI 3.14159265f

/* ---------------------------------------------------------------- math */
typedef struct { float x, y, z; } V;
static inline V v3(float x, float y, float z) { V r = {x, y, z}; return r; }
static inline V add(V a, V b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
static inline V sub(V a, V b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
static inline V mul(V a, float s) { return v3(a.x * s, a.y * s, a.z * s); }
static inline float dot(V a, V b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline float len(V a) { return sqrtf(dot(a, a)); }
static inline V norm(V a) { float l = len(a); return l > 1e-6f ? mul(a, 1 / l) : v3(0, 0, 0); }
static inline V cross(V a, V b) { return v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x); }
static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

/* --------------------------------------------------------------- world */
enum { ROOF, WALL, BAR, ANCHOR, PAD, BOUNCE, BOOST, BLOCK };
typedef struct { V lo, hi; int kind; } Box;
typedef struct { V pos; float cool, flash; int alive; } Drone;
typedef struct { V pos, vel; float life; } Bolt;

#define MAXBOX 1024
#define MAXDRONE 64
#define MAXBOLT 32

static Box boxes[MAXBOX];
static int nbox;
static Drone drones[MAXDRONE];
static int ndrone;
static Bolt bolts[MAXBOLT];
static Box goal;
static const char *level_name, *level_tip;
static void set_goal(float x, float y, float z);
#define NLEVELS 4

static void B(int kind, float x0, float x1, float y0, float y1, float z0, float z1) {
    if (nbox >= MAXBOX) return;
    boxes[nbox].lo = v3(x0, y0, z0);
    boxes[nbox].hi = v3(x1, y1, z1);
    boxes[nbox++].kind = kind;
}
static void roof(float x0, float x1, float z0, float z1, float top) { B(ROOF, x0, x1, top - 45, top, z0, z1); }
static void drone(float x, float y, float z) {
    if (ndrone >= MAXDRONE) return;
    drones[ndrone].pos = v3(x, y, z);
    drones[ndrone].cool = 1.5f;
    drones[ndrone].flash = 0;
    drones[ndrone++].alive = 1;
}

/* Route hints for the automated playtester (compiled only with -DBOT). */
#ifdef BOT
typedef struct { float z0, z1, x, yaw; int jump, slide, teth; V anchor; } Hint;
static Hint hints[512];
static int nhint;
static void hint(float z0, float z1, float x, float yaw, int jump, int slide) {
    hints[nhint++] = (Hint){z0, z1, x, yaw, jump, slide, 0, {0, 0, 0}};
}
static void hint_tether(float z0, float z1, V a) { hints[nhint++] = (Hint){z0, z1, 0, 0, 0, 0, 1, a}; }
#else
#define hint(...) ((void)0)
#define hint_tether(...) ((void)0)
#endif

/* ---- course pieces. Each starts at the far edge of the last roof (Z, Y). */
static float Z, Y;
static void land(float gap, float length) {
    Z += gap;
    roof(-5, 5, Z, Z + length, Y);
    Z += length;
}
static void edge_jump(float yaw) { hint(Z - 1.3f, Z - 0.3f, 0, yaw, 1, 0); }

static void hop(float gap, float dy, float length) {
    edge_jump(0);
    Y += dy;
    land(gap, length);
}
static void slide(int bars) {
    edge_jump(0);
    float length = 8 + bars * 12;
    for (int i = 0; i < bars; i++) {
        float z = Z + 4 + 12 + i * 12;
        B(BAR, -5, 5, Y + 1.25f, Y + 4.5f, z, z + 2);
        hint(z - 4, z + 2.6f, 0, 0, 0, 1);
    }
    land(4, length);
}
static void wallbox(int side, float z0, float z1) {
    B(WALL, side > 0 ? 4 : -5, side > 0 ? 5 : -4, Y - 5, Y + 6, z0, z1);
}
static void wallrun(int side, float length) {
    edge_jump(side * 0.4f);
    wallbox(side, Z + 2, Z + 19);
    hint(Z - 0.3f, Z + 14.5f, side * 4.5f, 0, 0, 0);
    hint(Z + 14.5f, Z + 16.5f, side * 4.5f, 0, 1, 0);
    land(17, length);
}
/* two walls with no roof between: kick off the first to reach the second */
static void kickoff(int side, float length) {
    edge_jump(side * 0.4f);
    wallbox(side, Z + 2, Z + 18);
    wallbox(-side, Z + 17, Z + 36);
    hint(Z - 0.3f, Z + 13, side * 4.5f, 0, 0, 0);
    hint(Z + 13, Z + 29.5f, -side * 4.5f, -side * 0.35f, 1, 0);
    hint(Z + 29.5f, Z + 32, -side * 4.5f, 0, 1, 0);
    land(32, length);
}
static void anchor(float z) {
    B(ANCHOR, -2, 2, Y + 12, Y + 13.5f, z - 1, z + 1);
}
static void tether(int count, float length) {
    edge_jump(0);
    float gap = 24 + (count - 1) * 18;
    for (int i = 0; i < count; i++) {
        float z = Z + 14 + i * 18;
        anchor(z);
        hint_tether(z - 13, z - (i == count - 1 ? 5 : 1), v3(0, Y + 12.75f, z));
    }
    land(gap, length + 14);
}
/* bounce pad at the roof edge, up to a higher roof */
static void bounce(float rise, float length) {
    B(BOUNCE, -2.5f, 2.5f, Y - 0.5f, Y + 0.06f, Z - 3, Z - 0.2f);
    Y += rise;
    land(4, length);
}
/* speed strip into a very long jump */
static void boost(float gap, float length) {
    B(BOOST, -2, 2, Y - 0.5f, Y + 0.06f, Z - 7, Z);
    edge_jump(0);
    land(gap, length);
}
static void beams(int count) {
    for (int i = 0; i < count; i++) {
        float x = (i & 1) ? 1.6f : -1.6f;
        hint(Z - 1.3f, Z - 0.3f, x, 0, 1, 0);
        hint(Z - 0.3f, Z + 14.7f, x, 0, 0, 0);
        roof(x - 1.1f, x + 1.1f, Z + 3.5f, Z + 16, Y);
        Z += 16;
    }
    edge_jump(0);
    land(3.5f, 16);
}
/* long roof with cover and drones */
static void arena(int n, float length) {
    edge_jump(0);
    float z = Z + 4;
    for (int i = 0; i < n; i++) {
        float side = (i & 1) ? 1.0f : -1.0f;
        float dz = z + 14 + i * (length - 20) / (n ? n : 1);
        drone(side * 3.0f, Y + 2.8f, dz);
        B(BLOCK, side > 0 ? -5 : 2.4f, side > 0 ? -2.4f : 5, Y, Y + 1.3f, dz - 6, dz - 4.5f);
    }
    land(4, length);
}

static void begin(void) {
    Z = 18, Y = 0;
    roof(-5, 5, -4, Z, 0);
}
static void finish(void) {
    edge_jump(0);
    land(4, 20);
    set_goal(0, Y, Z - 7);
    /* distant scenery */
    float length = Z;
    for (int i = 0; i * 19 < length + 60; i++) {
        float z = i * 19.0f;
        roof(-36 - (i % 3) * 4, -26, z, z + 10, (float)((i * 37) % 23) - 8 + Y * z / length);
        roof(26, 35 + (i % 4) * 3, z + 6, z + 14, (float)((i * 53) % 19) - 7 + Y * z / length);
    }
}
static void set_goal(float x, float y, float z) {
    goal.lo = v3(x - 1.5f, y, z - 1.5f);
    goal.hi = v3(x + 1.5f, y + 4, z + 1.5f);
    goal.kind = PAD;
}

static void load_level(int n) {
    nbox = ndrone = 0;
    memset(bolts, 0, sizeof bolts);
#ifdef BOT
    nhint = 0;
#endif
    begin();
    if (n == 0) {
        level_name = "1: CLOCKING IN";
        level_tip = "New: PINK pads bounce you. BLUE strips launch you. Every roof is a checkpoint.";
        hop(4, 0, 16); hop(5, 1, 16); slide(1); hop(4.5f, -1, 18);
        wallrun(1, 18); hop(4, 0, 14); wallrun(-1, 18);
        bounce(5, 20); hop(5, -2, 16); slide(2);
        boost(13, 24); arena(2, 40); tether(1, 22);
        hop(5, 1, 14); beams(3); bounce(5, 18); wallrun(1, 18);
        boost(14, 22); slide(1); tether(1, 24); hop(5, -3, 16);
        arena(3, 46); wallrun(-1, 16); wallrun(1, 16); bounce(5, 20);
    } else if (n == 1) {
        level_name = "2: THE FACTORY MILE";
        level_tip = "Kick from wall to wall: jump off the first, hold W into the second.";
        hop(5, 0, 16); slide(2); kickoff(1, 20); arena(3, 44);
        beams(4); tether(2, 24); bounce(5, 18); bounce(5, 20);
        hop(6, -6, 18); boost(14, 22); wallrun(-1, 16); kickoff(-1, 20);
        slide(3); tether(1, 20); tether(1, 20); arena(3, 48);
        boost(15, 22); beams(3); kickoff(1, 18); bounce(5, 20);
        hop(5, -2, 16); tether(2, 26); arena(4, 56); slide(2);
    } else if (n == 2) {
        level_name = "3: HIGH RISE";
        level_tip = "All the way up. Breathe. Use Q to slow time before a tricky jump.";
        bounce(5, 18); bounce(5, 18); wallrun(1, 16); hop(4, 1.2f, 14);
        tether(1, 20); beams(3); bounce(6, 20); arena(3, 44);
        kickoff(1, 18); bounce(5, 18); slide(2); tether(2, 24);
        hop(4, 1.2f, 14); hop(4, 1.2f, 14); hop(4, 1.2f, 16); boost(13, 22);
        wallrun(-1, 14); wallrun(1, 14); bounce(6, 20); arena(4, 52);
        beams(5); tether(3, 26); bounce(5, 16); bounce(5, 16); bounce(5, 24);
        kickoff(-1, 20); slide(3); boost(14, 26); tether(2, 24);
    } else {
        level_name = "4: LAST PARCEL";
        level_tip = "The whole city between you and the drop. Good luck, courier.";
        slide(3); boost(15, 22); kickoff(1, 18); kickoff(-1, 20); arena(4, 52);
        tether(3, 24); hop(6, -5, 16); beams(5); bounce(6, 18); wallrun(1, 14);
        wallrun(-1, 14); wallrun(1, 16); tether(1, 18); boost(15, 20); slide(2);
        arena(5, 64); bounce(5, 18); kickoff(1, 18); tether(2, 22); beams(4);
        bounce(5, 18); bounce(5, 18); hop(7, -8, 20); boost(16, 24); tether(3, 28);
        arena(5, 60); slide(3); kickoff(-1, 20); wallrun(1, 16); tether(4, 30);
    }
    finish();
}

/* -------------------------------------------------------------- player */
enum { K_W, K_A, K_S, K_D, K_LEFT, K_RIGHT, K_UP, K_DOWN, K_JUMP, K_SLIDE, K_SHIFT, K_CTRL, K_FIRE, K_TETHER, K_COUNT };
static int held[K_COUNT], tapped[K_COUNT];

typedef struct {
    V pos, vel, anchor, wall_n, check;
    float yaw, pitch, roll, eye, hp;
    float boost_t, saved_t, coyote, jumpbuf, wall_t, wall_cool, fire_cool, hurt, muzzle, look_t;
    int ground, sliding, wallrun, tether;
} Player;
static Player P;

#define RADIUS 0.35f
static float height(void) { return P.sliding ? 0.9f : 1.7f; }

static int overlaps(V p, float h) {
    for (int i = 0; i < nbox; i++) {
        Box *b = &boxes[i];
        if (p.x + RADIUS > b->lo.x && p.x - RADIUS < b->hi.x && p.y + h > b->lo.y && p.y < b->hi.y &&
            p.z + RADIUS > b->lo.z && p.z - RADIUS < b->hi.z)
            return i + 1;
    }
    return 0;
}

static void spawn(V at) {
    memset(&P, 0, sizeof P);
    P.pos = P.check = at;
    P.eye = 1.55f;
    P.hp = 3;
    memset(bolts, 0, sizeof bolts);
}

static int deaths;
static void respawn(void) {
    V c = P.check;
    spawn(c);
    for (int i = 0; i < ndrone; i++) drones[i].cool = 1.5f;
}

static V look_dir(void) {
    return v3(sinf(P.yaw) * cosf(P.pitch), sinf(P.pitch), cosf(P.yaw) * cosf(P.pitch));
}

/* is there a box of this kind right under the player's feet? */
static int under(int kind) {
    for (int i = 0; i < nbox; i++) {
        Box *b = &boxes[i];
        if (b->kind == kind && P.pos.x > b->lo.x - 0.2f && P.pos.x < b->hi.x + 0.2f && P.pos.z > b->lo.z - 0.2f &&
            P.pos.z < b->hi.z + 0.2f && P.pos.y > b->hi.y - 0.15f && P.pos.y < b->hi.y + 0.12f)
            return 1;
    }
    return 0;
}

/* returns entry distance of a ray into a box, or -1 */
static inline float ray_box(V o, V inv, const Box *b) {
    float a = (b->lo.x - o.x) * inv.x, c = (b->hi.x - o.x) * inv.x;
    float t0 = fminf(a, c), t1 = fmaxf(a, c);
    a = (b->lo.y - o.y) * inv.y, c = (b->hi.y - o.y) * inv.y;
    t0 = fmaxf(t0, fminf(a, c)), t1 = fminf(t1, fmaxf(a, c));
    a = (b->lo.z - o.z) * inv.z, c = (b->hi.z - o.z) * inv.z;
    t0 = fmaxf(t0, fminf(a, c)), t1 = fminf(t1, fmaxf(a, c));
    return (t1 >= t0 && t0 > 0.02f) ? t0 : -1;
}

static inline V inverse(V d) {
    return v3(1 / (fabsf(d.x) < 1e-6f ? 1e-6f : d.x), 1 / (fabsf(d.y) < 1e-6f ? 1e-6f : d.y),
              1 / (fabsf(d.z) < 1e-6f ? 1e-6f : d.z));
}

static float raycast(V o, V d, float maxd) {
    V inv = inverse(d);
    float best = maxd;
    for (int i = 0; i < nbox; i++) {
        float t = ray_box(o, inv, &boxes[i]);
        if (t > 0 && t < best) best = t;
    }
    return best;
}

static V eye_pos(void) { return v3(P.pos.x, P.pos.y + P.eye, P.pos.z); }

static void shoot(void) {
    V o = eye_pos(), d = look_dir();
    int hit = -1;
    float best = 1e9f;
    for (int i = 0; i < ndrone; i++) {
        if (!drones[i].alive) continue;
        V to = sub(drones[i].pos, o);
        float along = dot(to, d);
        if (along <= 0) continue;
        float off = len(sub(to, mul(d, along)));
        /* generous cone: aiming with arrow keys is hard */
        if (off < 1.0f + along * 0.07f && along < best && raycast(o, norm(to), len(to)) >= len(to) - 0.1f)
            best = along, hit = i;
    }
    if (hit >= 0) drones[hit].alive = 0, drones[hit].flash = 0.35f;
    P.fire_cool = 0.3f;
    P.muzzle = 0.08f;
}

static void move_axis(int axis, float d) {
    float *c = axis == 0 ? &P.pos.x : axis == 1 ? &P.pos.y : &P.pos.z;
    float *vel = axis == 0 ? &P.vel.x : axis == 1 ? &P.vel.y : &P.vel.z;
    *c += d;
    int hit;
    while ((hit = overlaps(P.pos, height()))) {
        Box *b = &boxes[hit - 1];
        float lo = axis == 0 ? b->lo.x : axis == 1 ? b->lo.y : b->lo.z;
        float hi = axis == 0 ? b->hi.x : axis == 1 ? b->hi.y : b->hi.z;
        if (axis == 1) {
            if (d <= 0) *c = hi + 0.0005f, P.ground = 1;
            else *c = lo - height() - 0.0005f;
        } else {
            /* mantle small ledges so near misses still land */
            float step = b->hi.y - P.pos.y;
            V up = P.pos;
            up.y = b->hi.y + 0.001f;
            if (step > 0 && step < 0.6f && !overlaps(up, height())) {
                P.pos.y = up.y;
                if (P.vel.y < 0) P.vel.y = 0;
                continue;
            }
            *c = d > 0 ? lo - RADIUS - 0.0005f : hi + RADIUS + 0.0005f;
        }
        *vel = 0;
    }
}

/* one physics step; returns 1 when the goal is reached */
static int step(float dt) {
    float turn = (float)(held[K_RIGHT] - held[K_LEFT]), tilt = (float)(held[K_UP] - held[K_DOWN]);
    P.look_t = (turn != 0 || tilt != 0) ? P.look_t + dt : 0;
    float rate = P.look_t < 0.12f ? 1.3f : 3.0f;   /* tap for fine aim, hold to whip */
    P.yaw += turn * rate * dt;
    P.pitch = clampf(P.pitch + tilt * rate * 0.7f * dt, -1.45f, 1.45f);

    float f = (float)(held[K_W] - held[K_S]), s = (float)(held[K_D] - held[K_A]);
    V fwd = v3(sinf(P.yaw), 0, cosf(P.yaw)), right = v3(cosf(P.yaw), 0, -sinf(P.yaw));
    V wish = norm(add(mul(fwd, f), mul(right, s)));
    float hs = sqrtf(P.vel.x * P.vel.x + P.vel.z * P.vel.z);

    /* slide */
    int want = held[K_SLIDE] || held[K_SHIFT] || held[K_CTRL];
    if (want && !P.sliding) {
        P.sliding = 1;
        if (P.ground && hs > 4 && hs < 14) P.vel.x *= 1.35f, P.vel.z *= 1.35f;
    } else if (!want && P.sliding && !overlaps(P.pos, 1.7f)) {
        P.sliding = 0;
    }

    if (tapped[K_JUMP]) P.jumpbuf = 0.14f, tapped[K_JUMP] = 0;
    P.coyote = P.ground ? 0.12f : P.coyote - dt;

    /* tether */
    if (tapped[K_TETHER]) {
        tapped[K_TETHER] = 0;
        V d = look_dir(), o = eye_pos();
        float best = 45, aim = 0.93f;
        V inv = inverse(d);
        int hit = -1;
        for (int i = 0; i < nbox; i++) {
            float t = ray_box(o, inv, &boxes[i]);
            if (t > 0 && t < best) best = t, hit = i;
        }
        /* snap to a nearby yellow block if aim is close */
        for (int i = 0; i < nbox; i++) {
            if (boxes[i].kind != ANCHOR) continue;
            V c = mul(add(boxes[i].lo, boxes[i].hi), 0.5f), to = sub(c, o);
            if (len(to) < 30 && dot(norm(to), d) > aim) {
                aim = dot(norm(to), d);
                P.anchor = c, P.tether = 1, hit = -2;
            }
        }
        if (hit >= 0) P.anchor = add(o, mul(d, best)), P.tether = 1;
    }
    if (!held[K_TETHER]) P.tether = 0;

    /* wall detection */
    P.wall_cool -= dt;
    int touching = 0;
    V n = v3(0, 0, 0);
    if (!P.ground && P.wall_cool <= 0) {
        static const float dirs[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
        for (int i = 0; i < 8 && !touching; i++) {
            float reach = i < 4 ? 0.2f : 0.7f;
            V q = add(P.pos, v3(dirs[i % 4][0] * reach, 0.2f, dirs[i % 4][1] * reach));
            int h = overlaps(q, height() - 0.4f);
            if (h && boxes[h - 1].kind == WALL) touching = 1, n = v3(-dirs[i % 4][0], 0, -dirs[i % 4][1]);
        }
    }
    int was = P.wallrun;
    P.wallrun = touching && held[K_W] && hs > 3 && P.vel.y < 6 && P.wall_t < 2.4f && !P.tether;
    if (P.wallrun) {
        P.wall_n = n;
        P.wall_t += dt;
        V along = sub(v3(P.vel.x, 0, P.vel.z), mul(n, dot(P.vel, n)));
        float sp = len(along);
        along = mul(norm(along), fmaxf(sp, 11));
        P.vel.x = along.x - n.x * 3;   /* stick to the wall */
        P.vel.z = along.z - n.z * 3;
        if (!was) P.vel.y = fmaxf(P.vel.y, 2.5f);
    }

    if (P.jumpbuf > 0) {
        if (P.wallrun || (touching && !P.ground)) {
            P.vel = add(P.vel, mul(n, 8));
            P.vel.y = 8.5f;
            P.wall_cool = 0.3f, P.wall_t = 0, P.wallrun = 0, P.jumpbuf = 0;
        } else if (P.coyote > 0) {
            P.vel.y = 8.4f;
            P.coyote = P.jumpbuf = 0;
            P.ground = 0;
        }
    }
    P.jumpbuf -= dt;

    if (P.ground && !P.sliding && P.boost_t <= 0) {
        float k = clampf(14 * dt, 0, 1);
        P.vel.x += (wish.x * 9.5f - P.vel.x) * k;
        P.vel.z += (wish.z * 9.5f - P.vel.z) * k;
    } else if (P.ground && P.boost_t <= 0) {
        float k = 1 - 0.7f * dt;
        P.vel.x *= k, P.vel.z *= k;
        /* allow creeping while crouched */
        if (hs < 4) P.vel.x += wish.x * 20 * dt, P.vel.z += wish.z * 20 * dt;
    } else if (!P.ground && !P.wallrun) {
        /* air control that never eats momentum */
        float cur = P.vel.x * wish.x + P.vel.z * wish.z;
        float a = clampf(9.5f - cur, 0, 30 * dt);
        P.vel.x += wish.x * a, P.vel.z += wish.z * a;
        /* steer: swing the velocity toward where you push, keeping its speed */
        float h0 = sqrtf(P.vel.x * P.vel.x + P.vel.z * P.vel.z);
        if (dot(wish, wish) > 0.5f && h0 > 1 && P.vel.x * wish.x + P.vel.z * wish.z > 0) {
            float k2 = clampf(3 * dt, 0, 1);
            V turned = norm(v3(P.vel.x + (wish.x * h0 - P.vel.x) * k2, 0, P.vel.z + (wish.z * h0 - P.vel.z) * k2));
            P.vel.x = turned.x * h0, P.vel.z = turned.z * h0;
        }
    }

    float grav = P.wallrun ? 6 : P.tether ? 12 : 22;
    P.vel.y -= grav * dt;
    if (P.wallrun && P.vel.y < -1.5f) P.vel.y = -1.5f;
    if (P.tether) {
        V to = sub(P.anchor, eye_pos());
        float d = len(to);
        V u = norm(to);
        if (d > 2) P.vel = add(P.vel, mul(u, 34 * dt));
        float outward = dot(P.vel, u);
        if (outward < 0) P.vel = sub(P.vel, mul(u, outward));
        P.vel = mul(P.vel, 1 - 0.25f * dt);
    }
    float sp = len(P.vel);
    if (sp > 32) P.vel = mul(P.vel, 32 / sp);

    P.boost_t -= dt;
    if (under(BOOST)) {
        float h0 = sqrtf(P.vel.x * P.vel.x + P.vel.z * P.vel.z);
        V go = h0 > 1 ? v3(P.vel.x / h0, 0, P.vel.z / h0) : fwd;
        P.vel.x = go.x * 23, P.vel.z = go.z * 23;
        P.boost_t = 0.1f;
    }
    if (under(BOUNCE) && P.vel.y <= 0.5f) P.vel.y = 17.5f, P.coyote = 0, P.wall_t = 0;

    P.ground = 0;
    move_axis(1, P.vel.y * dt);
    move_axis(0, P.vel.x * dt);
    move_axis(2, P.vel.z * dt);
    if (P.ground) {
        P.wall_t = 0;
        /* checkpoint: the near end of whichever roof you are standing on */
        V probe = P.pos;
        probe.y -= 0.01f;
        int h = overlaps(probe, 0.02f);
        if (h && boxes[h - 1].kind == ROOF) {
            Box *b = &boxes[h - 1];
            V c = v3((b->lo.x + b->hi.x) / 2, b->hi.y + 0.01f, b->lo.z + 2);
            if (c.z > P.check.z) P.check = c, P.hp = 3, P.saved_t = 1.5f;
        }
    }

    P.eye += ((P.sliding ? 0.75f : 1.55f) - P.eye) * clampf(18 * dt, 0, 1);
    float roll_to = 0;
    if (P.wallrun) roll_to = dot(P.wall_n, right) * 0.22f;
    P.roll += (roll_to - P.roll) * clampf(10 * dt, 0, 1);

    P.fire_cool -= dt, P.muzzle -= dt, P.hurt -= dt, P.saved_t -= dt;
    if ((held[K_FIRE] || tapped[K_FIRE]) && P.fire_cool <= 0) shoot();
    tapped[K_FIRE] = 0;

    /* drones and their bolts */
    V chest = add(P.pos, v3(0, P.sliding ? 0.5f : 1.0f, 0));
    for (int i = 0; i < ndrone; i++) {
        Drone *d = &drones[i];
        d->flash -= dt;
        if (!d->alive) continue;
        V to = sub(chest, d->pos);
        float dist = len(to);
        if (dist > 30 || raycast(d->pos, norm(to), dist) < dist) continue;
        d->cool -= dt;
        if (d->cool > 0) continue;
        d->cool = 2.0f;
        for (int j = 0; j < MAXBOLT; j++)
            if (bolts[j].life <= 0) {
                bolts[j].pos = d->pos;
                bolts[j].vel = mul(norm(to), 15);
                bolts[j].life = 4;
                break;
            }
    }
    for (int j = 0; j < MAXBOLT; j++) {
        Bolt *b = &bolts[j];
        if (b->life <= 0) continue;
        b->life -= dt;
        b->pos = add(b->pos, mul(b->vel, dt));
        if (len(sub(b->pos, chest)) < 0.65f) b->life = 0, P.hp -= 1, P.hurt = 0.3f;
        for (int i = 0; i < nbox; i++)
            if (b->pos.x > boxes[i].lo.x && b->pos.x < boxes[i].hi.x && b->pos.y > boxes[i].lo.y &&
                b->pos.y < boxes[i].hi.y && b->pos.z > boxes[i].lo.z && b->pos.z < boxes[i].hi.z)
                b->life = 0;
    }

    if (P.pos.y < P.check.y - 16 || P.hp <= 0) respawn(), deaths++;
    return P.pos.x > goal.lo.x && P.pos.x < goal.hi.x && P.pos.z > goal.lo.z && P.pos.z < goal.hi.z &&
           P.pos.y > goal.lo.y - 0.5f && P.pos.y < goal.hi.y;
}

/* ------------------------------------------------------------ renderer */
typedef struct { uint32_t fg, bg; char ch; } Cell;
static int cols, rows, W, H, offx, offy, full_view;
static uint32_t *pix;
static float *zbuf;
static V *rays, *invs;
static Cell *prev;
static char *text;
static uint32_t *textc;
static float clock_s;

static void resize(int c, int r) {
    cols = c, rows = r;
    W = full_view || c < 200 ? c : 200;
    int vr = full_view || r < 60 ? r : 60;
    H = vr * 2;
    offx = (c - W) / 2, offy = (r - vr) / 2;
    pix = realloc(pix, sizeof *pix * W * H);
    zbuf = realloc(zbuf, sizeof *zbuf * W * H);
    rays = realloc(rays, sizeof *rays * W * H);
    invs = realloc(invs, sizeof *invs * W * H);
    prev = realloc(prev, sizeof *prev * W * vr);
    text = realloc(text, W * vr);
    textc = realloc(textc, sizeof *textc * W * vr);
    if (!pix || !zbuf || !rays || !invs || !prev || !text || !textc) exit(1);
    memset(prev, 0xff, sizeof *prev * W * vr);
}

static uint32_t rgb(float r, float g, float b) {
    return ((uint32_t)clampf(r, 0, 255) << 16 | (uint32_t)clampf(g, 0, 255) << 8 | (uint32_t)clampf(b, 0, 255)) & 0xFCFCFC;
}

static const V palette[] = {{92, 98, 128}, {30, 190, 170}, {255, 140, 40}, {255, 220, 60}, {90, 255, 130},
                            {255, 80, 200}, {60, 160, 255}, {130, 110, 100}, {240, 60, 90}, {255, 120, 60}};
enum { C_DRONE = 8, C_BOLT = 9 };
/* sky: horizon, zenith, fog */
static const V themes[NLEVELS][3] = {
    {{235, 110, 100}, {20, 20, 70}, {120, 70, 110}},
    {{60, 150, 110}, {5, 18, 30}, {40, 90, 90}},
    {{250, 190, 130}, {60, 110, 190}, {170, 140, 150}},
    {{140, 30, 60}, {8, 4, 16}, {80, 25, 55}},
};
static int theme;

static void draw_box(const Box *b, int color, int glow, V eye, V f, V r, V u, float tx, float ty) {
    /* screen bounds of the box, clipping its edges against the near plane */
    V c[8];
    for (int i = 0; i < 8; i++) {
        V w = sub(v3(i & 1 ? b->hi.x : b->lo.x, i & 2 ? b->hi.y : b->lo.y, i & 4 ? b->hi.z : b->lo.z), eye);
        c[i] = v3(dot(w, r), dot(w, u), dot(w, f));
    }
    const float nearz = 0.05f;
    float minx = 1e9f, maxx = -1e9f, miny = 1e9f, maxy = -1e9f;
#define PROJECT(q) do { V q_ = (q); float sx = (q_.x / (q_.z * tx) + 1) * 0.5f * W, sy = (1 - q_.y / (q_.z * ty)) * 0.5f * H; \
        minx = fminf(minx, sx), maxx = fmaxf(maxx, sx), miny = fminf(miny, sy), maxy = fmaxf(maxy, sy); } while (0)
    for (int i = 0; i < 8; i++) {
        if (c[i].z >= nearz) PROJECT(c[i]);
        for (int bit = 1; bit < 8; bit <<= 1) {
            int j = i | bit;
            if (j == i || (c[i].z >= nearz) == (c[j].z >= nearz)) continue;
            float t = (nearz - c[i].z) / (c[j].z - c[i].z);
            V q = add(c[i], mul(sub(c[j], c[i]), t));
            q.z = nearz;
            PROJECT(q);
        }
    }
#undef PROJECT
    if (maxx < 0 || maxy < 0 || minx >= W || miny >= H) return;
    int x0 = (int)fmaxf(minx - 1, 0), x1 = (int)fminf(maxx + 1, W - 1);
    int y0 = (int)fmaxf(miny - 1, 0), y1 = (int)fminf(maxy + 1, H - 1);
    float px = 2 * tx / W;
    V base = palette[color];
    for (int y = y0; y <= y1; y++)
        for (int x = x0; x <= x1; x++) {
            int k = y * W + x;
            float t = ray_box(eye, invs[k], b);
            if (t < 0 || t >= zbuf[k]) continue;
            zbuf[k] = t;
            V p = add(eye, mul(rays[k], t));
            float ex = fminf(p.x - b->lo.x, b->hi.x - p.x), ey = fminf(p.y - b->lo.y, b->hi.y - p.y),
                  ez = fminf(p.z - b->lo.z, b->hi.z - p.z);
            /* the smallest of the three distances names the face */
            float light, a, c2;
            int top = 0;
            if (ex <= ey && ex <= ez) light = 0.72f, a = ey, c2 = ez;
            else if (ey <= ez) top = p.y > (b->lo.y + b->hi.y) / 2, light = top ? 1.0f : 0.45f, a = ex, c2 = ez;
            else light = 0.58f, a = ex, c2 = ey;
            float lw = fmaxf(0.035f, t * px * 0.7f);
            int edge = a < lw || c2 < lw;
            if (top && !edge && (((int)floorf(p.x * 0.5f) + (int)floorf(p.z * 0.5f)) & 1)) light *= 0.86f;
            /* lit windows on building sides */
            V col = mul(base, light);
            if (color == ROOF && !top && !edge && p.y < b->hi.y - 0.8f) {
                float hz = ex <= ez ? p.z : p.x;
                int wx = (int)floorf(hz * 0.6f), wy = (int)floorf(p.y * 0.5f);
                if (hz * 0.6f - wx > 0.35f && p.y * 0.5f - wy > 0.45f && ((wx * 7 + wy * 13) & 7) < 2)
                    col = v3(230, 180, 100);
            }
            if (edge) col = color == ROOF ? v3(150, 170, 230) : mul(base, 1.35f);
            if (glow) col = mul(base, 0.8f + 0.25f * sinf(clock_s * 6 + p.y * 3));
            float fog = glow ? 0 : clampf((t - 25) / 110, 0, 0.85f);
            col = add(mul(col, 1 - fog), mul(themes[theme][2], fog));
            pix[k] = rgb(col.x, col.y, col.z);
        }
}

static void line(int x0, int y0, int x1, int y1, uint32_t c) {
    int n = abs(x1 - x0) > abs(y1 - y0) ? abs(x1 - x0) : abs(y1 - y0);
    if (n > 2000) n = 2000;
    for (int i = 0; i <= n; i++) {
        int x = x0 + (x1 - x0) * i / (n ? n : 1), y = y0 + (y1 - y0) * i / (n ? n : 1);
        if (x >= 0 && x < W && y >= 0 && y < H) pix[y * W + x] = c;
    }
}

static void render(void) {
    V eye = eye_pos(), f = look_dir();
    V r = v3(cosf(P.yaw), 0, -sinf(P.yaw)), u = cross(f, r);
    float cr = cosf(P.roll), sr = sinf(P.roll);
    V r2 = add(mul(r, cr), mul(u, sr)), u2 = sub(mul(u, cr), mul(r, sr));
    r = r2, u = u2;
    float speed = len(P.vel);
    float tx = 1.19f + clampf((speed - 10) * 0.012f, 0, 0.25f);   /* speed widens the view */
    float ty = tx * H / W;

    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            int k = y * W + x;
            float sx = ((x + 0.5f) / W * 2 - 1) * tx, sy = (1 - (y + 0.5f) / H * 2) * ty;
            V d = add(f, add(mul(r, sx), mul(u, sy)));
            rays[k] = d, invs[k] = inverse(d), zbuf[k] = 1e9f;
            float h = d.y / sqrtf(dot(d, d));
            V sky;
            if (h > 0) {
                float a = clampf(h * 2.2f, 0, 1);
                sky = add(mul(themes[theme][0], 1 - a), mul(themes[theme][1], a));
                V sd = sub(mul(d, 1 / sqrtf(dot(d, d))), v3(0.26f, 0.17f, 0.95f));
                if (dot(sd, sd) < 0.008f) sky = v3(255, 215, 150);
            } else {
                float a = clampf(-h * 2.5f, 0, 1);
                sky = mul(themes[theme][2], 1 - 0.9f * a);
            }
            pix[k] = rgb(sky.x, sky.y, sky.z);
        }

    /* only what is within view range, nearest first so hidden pixels are skipped early */
    static struct { float d; int i; } order[MAXBOX];
    int no = 0;
    for (int i = 0; i < nbox; i++) {
        Box *b = &boxes[i];
        float dz = fmaxf(fmaxf(b->lo.z - eye.z, eye.z - b->hi.z), 0);
        float dx = fmaxf(fmaxf(b->lo.x - eye.x, eye.x - b->hi.x), 0);
        if (dz > 140) continue;
        float d = dz * dz + dx * dx;
        int j = no++;
        while (j > 0 && order[j - 1].d > d) order[j] = order[j - 1], j--;
        order[j].d = d, order[j].i = i;
    }
    for (int k = 0; k < no; k++) {
        const Box *b = &boxes[order[k].i];
        int glow = b->kind == BOUNCE || b->kind == BOOST;
        draw_box(b, b->kind, glow, eye, f, r, u, tx, ty);
    }
    draw_box(&goal, PAD, 1, eye, f, r, u, tx, ty);
    for (int i = 0; i < ndrone; i++) {
        Drone *d = &drones[i];
        if (!d->alive && d->flash <= 0) continue;
        float s = d->alive ? 0.55f : 0.55f + (0.35f - d->flash) * 4;
        V bob = add(d->pos, v3(0, sinf(clock_s * 2 + i) * 0.15f, 0));
        Box b = {sub(bob, v3(s, s * 0.6f, s)), add(bob, v3(s, s * 0.6f, s)), 0};
        draw_box(&b, d->alive ? C_DRONE : 2, !d->alive, eye, f, r, u, tx, ty);
    }
    for (int j = 0; j < MAXBOLT; j++)
        if (bolts[j].life > 0) {
            Box b = {sub(bolts[j].pos, v3(.18f, .18f, .18f)), add(bolts[j].pos, v3(.18f, .18f, .18f)), 0};
            draw_box(&b, C_BOLT, 1, eye, f, r, u, tx, ty);
        }

    int gx = W * 3 / 4, gy = H - 1;
    if (P.tether) {
        V w = sub(P.anchor, eye);
        float cz = dot(w, f);
        if (cz > 0.1f) {
            int sx = (int)((clampf(dot(w, r) / (cz * tx), -3, 3) + 1) * 0.5f * W);
            int sy = (int)((1 - clampf(dot(w, u) / (cz * ty), -3, 3)) * 0.5f * H);
            line(gx, gy - H / 7, sx, sy, rgb(255, 230, 120));
        }
    }
    /* blaster */
    for (int i = 0; i < H / 7; i++)
        for (int j = 0; j < 2 + i / 2; j++) line(gx + j + i / 2, gy - H / 7 + i, gx + j + i / 2, gy - H / 7 + i, rgb(40 + j * 8, 42 + j * 8, 55 + j * 9));
    if (P.muzzle > 0)
        for (int i = -3; i <= 3; i++) {
            line(gx - 3, gy - H / 7 - 3 + i, gx + 3, gy - H / 7 - 3 - i, rgb(255, 240, 150));
        }
    if (speed > 13)   /* speed streaks */
        for (int i = 0; i < 14; i++) {
            float a = i * 2.4f + (int)(clock_s * 30) * 1.7f;
            int ax = W / 2 + (int)(cosf(a) * W * 0.42f), ay = H / 2 + (int)(sinf(a) * H * 0.42f);
            line(ax, ay, W / 2 + (int)(cosf(a) * W * 0.49f), H / 2 + (int)(sinf(a) * H * 0.49f), rgb(220, 220, 250));
        }
    if (P.hurt > 0)
        for (int y = 0; y < H; y++)
            for (int x = 0; x < W; x++)
                if (x < 4 || x >= W - 4 || y < 4 || y >= H - 4) pix[y * W + x] = rgb(230, 30, 40);
    /* crosshair */
    for (int d = -3; d <= 3; d++)
        if (abs(d) > 1) {
            line(W / 2 + d, H / 2, W / 2 + d, H / 2, 0xFCFCFC);
            line(W / 2, H / 2 + d, W / 2, H / 2 + d, 0xFCFCFC);
        }
}

/* row < 0 counts from the bottom; col < 0 centers */
static void say(int col, int row, uint32_t color, const char *fmt, ...) {
    char s[256];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(s, sizeof s, fmt, ap);
    va_end(ap);
    int n = (int)strlen(s), vr = H / 2;
    if (row < 0) row += vr;
    if (col < 0) col = (W - n) / 2;
    if (row < 0 || row >= vr) return;
    for (int i = 0; i < n; i++)
        if (col + i >= 0 && col + i < W) text[row * W + col + i] = s[i], textc[row * W + col + i] = color;
}

/* --------------------------------------------------------------- output */
static char *out;
static size_t outn, outcap;
static void emit(const char *s, size_t n) {
    if (outn + n > outcap) {
        outcap = (outn + n) * 2;
        out = realloc(out, outcap);
        if (!out) exit(1);
    }
    memcpy(out + outn, s, n);
    outn += n;
}
static inline char *num(char *p, int v) {
    if (v >= 100) *p++ = '0' + v / 100;
    if (v >= 10) *p++ = '0' + v / 10 % 10;
    *p++ = '0' + v % 10;
    return p;
}
static void color(int layer, uint32_t c) {
    char b[24], *p = b;
    *p++ = 27, *p++ = '[', p = num(p, layer), *p++ = ';', *p++ = '2', *p++ = ';';
    p = num(p, c >> 16 & 255), *p++ = ';', p = num(p, c >> 8 & 255), *p++ = ';', p = num(p, c & 255), *p++ = 'm';
    emit(b, p - b);
}
static void write_all(const char *s, size_t n) {
    while (n) {
        ssize_t w = write(STDOUT_FILENO, s, n);
        if (w > 0) s += w, n -= w;
        else {
            struct pollfd pf = {STDOUT_FILENO, POLLOUT, 0};
            if (poll(&pf, 1, 1000) <= 0) return;
        }
    }
}

/* send only the cells that changed since the last frame */
static void present(void) {
    outn = 0;
    emit("\x1b[?2026h", 8);
    uint32_t fg = 0xffffffff, bg = 0xffffffff;
    int cx = -1, cy = -1;
    for (int y = 0; y < H / 2; y++)
        for (int x = 0; x < W; x++) {
            int k = y * W + x;
            Cell c = {pix[2 * y * W + x], pix[(2 * y + 1) * W + x], 0};
            if (text[k]) {
                c.ch = text[k];
                c.bg = (c.bg >> 1) & 0x7C7C7C;
                c.fg = textc[k];
            }
            if (prev[k].fg == c.fg && prev[k].bg == c.bg && prev[k].ch == c.ch) continue;
            prev[k] = c;
            if (x != cx || y != cy) {
                char b[24];
                emit(b, snprintf(b, sizeof b, "\x1b[%d;%dH", y + offy + 1, x + offx + 1));
            }
            if (c.bg != bg) color(48, bg = c.bg);
            if (!c.ch && c.fg == c.bg) emit(" ", 1);
            else {
                if (c.fg != fg) color(38, fg = c.fg);
                if (c.ch) emit(&c.ch, 1);
                else emit("\xe2\x96\x80", 3); /* upper half block */
            }
            cx = x + 1, cy = y;
        }
    emit("\x1b[0m\x1b[?2026l", 12);
    write_all(out, outn);
}

/* ---------------------------------------------------------------- input */
static volatile sig_atomic_t quit_flag, resize_flag = 1;
static struct termios saved_term;
static int term_active;

static void on_signal(int s) {
    if (s == SIGWINCH) resize_flag = 1;
    else quit_flag = 1;
}
static void restore_terminal(void) {
    if (!term_active) return;
    term_active = 0;
    const char *s = "\x1b[?2026l\x1b[<u\x1b[?1004l\x1b[0m\x1b[2J\x1b[?7h\x1b[?25h\x1b[?1049l";
    write_all(s, strlen(s));
    tcsetattr(STDIN_FILENO, TCSAFLUSH, &saved_term);
}

static int paused, want_restart, want_next, want_slow, want_quit, want_level;

static void key_event(int code, int mods, int ev) {
    int down = ev != 3, press = ev == 1, k = -1;
    int ctrl = (mods - 1) & 4;
    if (press && ctrl && code == 'c') { want_quit = 1; return; }
    switch (code) {
    case 'w': k = K_W; break;
    case 'a': k = K_A; break;
    case 's': k = K_S; break;
    case 'd': k = K_D; break;
    case ' ': k = K_JUMP; break;
    case 'c': k = K_SLIDE; break;
    case 57441: case 57447: k = K_SHIFT; break;
    case 57442: case 57448: k = K_CTRL; break;
    case 'f': k = K_FIRE; break;
    case 'e': k = K_TETHER; break;
    case -'A': k = K_UP; break;
    case -'B': k = K_DOWN; break;
    case -'C': k = K_RIGHT; break;
    case -'D': k = K_LEFT; break;
    case 27: case 'p': if (press) paused = !paused; return;
    case 'x': if (press && paused) want_quit = 1; return;
    case 'r': if (press) want_restart = 1; return;
    case 'q': if (press) want_slow = 1; return;
    case 13: if (press) want_next = 1; return;
    case '1': case '2': case '3': case '4': if (press) want_level = code - '0'; return;
    default: return;
    }
    if (press) tapped[k] = 1;
    held[k] = down;
}

/* Parses kitty keyboard sequences: CSI code[:shifted[:base]] ; mods[:event] u  (arrows end in A-D) */
static char inbuf[512];
static int inlen;
static void parse_input(void) {
    int i = 0;
    while (i < inlen) {
        if (inbuf[i] != 27) { i++; continue; }
        if (i + 1 >= inlen) break;
        if (inbuf[i + 1] != '[') { i++; continue; }
        int j = i + 2;
        while (j < inlen && (inbuf[j] < 0x40 || inbuf[j] > 0x7e)) j++;
        if (j >= inlen) break;
        char final = inbuf[j];
        if (final == 'O' && j == i + 2) memset(held, 0, sizeof held), paused = 1;   /* lost focus */
        int field[2][3] = {{0, 0, 0}, {1, 1, 0}}, a = 0, b = 0, seen = 0;
        for (int q = i + 2; q < j; q++) {
            char ch = inbuf[q];
            if (ch >= '0' && ch <= '9') {
                if (a < 2 && b < 3) {
                    if (!seen) field[a][b] = 0, seen = 1;
                    field[a][b] = field[a][b] * 10 + ch - '0';
                }
            } else if (ch == ':') b++, seen = 0;
            else if (ch == ';') a++, b = 0, seen = 0;
        }
        if (final == 'u') key_event(field[0][2] ? field[0][2] : field[0][0], field[1][0], field[1][1]);
        else if (final >= 'A' && final <= 'D') key_event(-final, field[1][0], field[1][1]);
        i = j + 1;
    }
    memmove(inbuf, inbuf + i, inlen - i);
    inlen -= i;
    if (inlen > 400) inlen = 0;
}
static void read_input(void) {
    struct pollfd pf = {STDIN_FILENO, POLLIN, 0};
    while (poll(&pf, 1, 0) > 0 && (pf.revents & POLLIN)) {
        ssize_t n = read(STDIN_FILENO, inbuf + inlen, sizeof inbuf - inlen);
        if (n <= 0) break;
        inlen += n;
        parse_input();
    }
}

static int setup_terminal(void) {
    if (!isatty(0) || !isatty(1) || tcgetattr(0, &saved_term)) {
        fprintf(stderr, "skydrop2: run me directly in a terminal.\n");
        return 0;
    }
    struct termios t = saved_term;
    t.c_lflag &= ~(ICANON | ECHO | ISIG | IEXTEN);
    t.c_iflag &= ~(IXON | ICRNL);
    t.c_cc[VMIN] = 0, t.c_cc[VTIME] = 0;
    tcsetattr(0, TCSAFLUSH, &t);
    /* ask for keyboard protocol flags, then device attributes as a sentinel */
    write_all("\x1b[?u\x1b[c", 7);
    char r[256];
    int n = 0;
    struct pollfd pf = {0, POLLIN, 0};
    while (n < 255 && poll(&pf, 1, 1000) > 0) {
        ssize_t got = read(0, r + n, 255 - n);
        if (got <= 0) break;
        n += got;
        r[n] = 0;
        if (memchr(r, 'c', n)) break;
    }
    r[n] = 0;
    char *q = strstr(r, "\x1b[?");
    int ok = 0;
    if (q) {
        q += 3;
        while (*q >= '0' && *q <= '9') q++;
        ok = *q == 'u';
    }
    if (!ok) {
        tcsetattr(0, TCSAFLUSH, &saved_term);
        fprintf(stderr, "skydrop2: this terminal does not report the kitty keyboard protocol.\n"
                        "Try kitty, Ghostty, WezTerm (enable_kitty_keyboard=true) or foot, outside tmux.\n");
        return 0;
    }
    term_active = 1;
    atexit(restore_terminal);
    signal(SIGINT, on_signal), signal(SIGTERM, on_signal), signal(SIGHUP, on_signal), signal(SIGWINCH, on_signal);
    /* alt screen first: the flag stack is per screen. 15 = disambiguate, events, alternates, all keys */
    const char *s = "\x1b[?1049h\x1b[?25l\x1b[?7l\x1b[2J\x1b[>15u\x1b[?1004h";
    write_all(s, strlen(s));
    return 1;
}

/* ----------------------------------------------------------------- game */
static double now(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec * 1e-9;
}

static float best_time[NLEVELS];
static void best_io(int save) {
    char path[1024];
    const char *home = getenv("HOME");
    if (!home) return;
    snprintf(path, sizeof path, "%s/.skydrop2_best", home);
    FILE *f = fopen(path, save ? "w" : "r");
    if (!f) return;
    for (int i = 0; i < NLEVELS; i++) {
        if (save) fprintf(f, "%.3f\n", best_time[i]);
        else if (fscanf(f, "%f", &best_time[i]) != 1) break;
    }
    fclose(f);
}

static void start_level(int n) {
    theme = n;
    load_level(n);
    deaths = 0;
    spawn(v3(0, 0.01f, 0));
}

int main(int argc, char **argv) {
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--full")) full_view = 1;
        else {
            printf("usage: skydrop2 [--full]\n  --full  use the whole terminal (default caps at 200x60 cells)\n");
            return 0;
        }
    }
    if (!setup_terminal()) return 1;
    best_io(0);
    int level = 0, done = 0, started = 0, slow = 0, too_small = 0;
    float timer = 0, focus = 3, fps = 60;
    double last = now(), next = last, acc = 0;
    start_level(level);

    while (!quit_flag && !want_quit) {
        double t = now();
        float frame = (float)(t - last);
        last = t;
        fps += (1.0f / fmaxf(frame, 1e-4f) - fps) * 0.05f;
        frame = fminf(frame, 0.05f);
        if (resize_flag) {
            resize_flag = 0;
            struct winsize ws = {0};
            ioctl(1, TIOCGWINSZ, &ws);
            int c = ws.ws_col ? ws.ws_col : 80, r = ws.ws_row ? ws.ws_row : 24;
            too_small = c < 60 || r < 20;
            resize(c, r);
            write_all("\x1b[0m\x1b[2J", 8);
        }
        read_input();

        if (want_level && (!started || paused || done))
            level = want_level - 1, start_level(level), timer = 0, focus = 3, done = 0, slow = 0, started = 0, paused = 0;
        want_level = 0;
        if (want_restart) start_level(level), timer = 0, focus = 3, done = 0, slow = 0, started = 0;
        if (want_next && done) {
            level = (level + 1) % NLEVELS;
            start_level(level), timer = 0, focus = 3, done = 0, slow = 0, started = 0;
        }
        if (want_slow) slow = !slow && focus > 0.2f;
        want_restart = want_next = want_slow = 0;
        for (int i = 0; i < K_COUNT; i++)
            if (held[i] || tapped[i]) started = 1;

        if (!paused && !done && !too_small) {
            if (slow) {
                focus -= frame;
                if (focus <= 0) focus = 0, slow = 0;
            } else focus = fminf(3, focus + frame * 0.25f);
            if (started) timer += frame;
            acc += frame * (slow ? 0.35f : 1.0f);
            clock_s += frame * (slow ? 0.35f : 1.0f);
            while (acc >= 1.0 / 240) {
                acc -= 1.0 / 240;
                if (started && step(1.0f / 240)) {
                    done = 1;
                    if (best_time[level] <= 0 || timer < best_time[level]) best_time[level] = timer, best_io(1);
                    break;
                }
            }
        }

        memset(text, 0, W * (H / 2));
        render();
        say(2, 1, 0xFCFCFC, " %s   TIME %6.2f   BEST %6.2f ", level_name, timer, best_time[level]);
        say(W - 12, 1, 0x80FC80, "%3.0f FPS", fps);
        say(2, -2, 0xFCD040, " SPEED %4.1f   HP %.*s%.*s   FOCUS %.*s ", len(P.vel), (int)P.hp, "###", 3 - (int)P.hp, "...",
            (int)(focus * 3 + 0.5f), "=========");
        if (slow) say(-1, 3, 0x80E0FC, " << FOCUS >> ");
        int pct = (int)clampf(P.pos.z / goal.lo.z * 100, 0, 100);
        char bar[31];
        for (int i = 0; i < 30; i++) bar[i] = i * 100 < pct * 30 ? '=' : '-';
        bar[30] = 0;
        say(2, 2, 0xFCFCFC, " [%s] %3d%%   FALLS %d ", bar, pct, deaths);
        if (P.saved_t > 0 && started) say(-1, 4, 0x80FC80, " CHECKPOINT ");
        if (!started) {
            say(-1, H / 4 - 7, 0xFCFCFC, "  S K Y D R O P   2  :  N I G H T   S H I F T  ");
            say(-1, H / 4 + 4, 0xFCD040, " %s ", level_tip);
            say(-1, H / 4 + 6, 0xFCFCFC, " WASD move  ARROWS look  SPACE jump  SHIFT/C slide ");
            say(-1, H / 4 + 7, 0xFCFCFC, " F shoot  E tether  Q focus  R restart level  ESC pause ");
            say(-1, H / 4 + 9, 0x80FC80, " Press 1-4 to pick a route, or any move key to start. ");
        }
        if (done) {
            say(-1, H / 4 - 3, 0x80FC80, "  DELIVERED in %.2f s with %d falls  ", timer, deaths);
            say(-1, H / 4 + 3, 0xFCFCFC, level == NLEVELS - 1 ? " All routes done! ENTER: from the top   R: retry " : " ENTER: next route   R: retry ");
        }
        if (paused) say(-1, H / 4, 0xFCFCFC, "  PAUSED - ESC to resume, X to quit  ");
        if (too_small) say(-1, H / 4, 0xFC4040, " Enlarge window (60x20 min) ");
        present();

        next += 1.0 / 60;
        double wait = next - now();
        if (wait > 0) {
            struct timespec ts = {0, (long)(wait * 1e9)};
            nanosleep(&ts, NULL);
        } else if (wait < -0.1) next = now();
    }
    restore_terminal();
    return 0;
}
