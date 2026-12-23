/* Nearest ray-triangle hits for many rays at once (used by the DFM checks).
 *
 * Plain C99, no dependencies. Built as a shared library and called from
 * featrec/raycast.py through ctypes:
 *   gcc -O3 -shared -fPIC -o featrec/_raycast.so featrec/raycast.c -lm
 *
 * A bounding volume hierarchy over the triangles (split at the median
 * centroid along the longest axis, so the tree stays balanced; leaves of at
 * most LEAF_SIZE triangles) is built once per call; each ray then walks it,
 * nearer child first. */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define LEAF_SIZE 4
#define STACK_SIZE 128 /* balanced tree: depth stays far below this */

#ifdef _WIN32
#define EXPORT __declspec(dllexport)
#else
#define EXPORT
#endif

typedef struct {
    double lo[3], hi[3];
    int left, right;   /* children (inner node) or -1 */
    int start, count;  /* triangle range in order[] (leaf) */
} Node;

typedef struct {
    const double *tris; /* ntri x 3 vertices x 3 coordinates */
    double *centroid;
    int *order;
    Node *nodes;
    int nnodes;
} Bvh;

static void bounds(const Bvh *b, int start, int count, double lo[3], double hi[3]) {
    for (int k = 0; k < 3; k++) { lo[k] = INFINITY; hi[k] = -INFINITY; }
    for (int i = start; i < start + count; i++) {
        const double *t = b->tris + 9 * (size_t)b->order[i];
        for (int v = 0; v < 3; v++)
            for (int k = 0; k < 3; k++) {
                if (t[3 * v + k] < lo[k]) lo[k] = t[3 * v + k];
                if (t[3 * v + k] > hi[k]) hi[k] = t[3 * v + k];
            }
    }
}

/* Reorders order[lo..hi] so that the k-th smallest centroid coordinate
 * along axis sits at index k, smaller ones before it (quickselect). */
static void select_median(Bvh *b, int lo, int hi, int k, int axis) {
    while (lo < hi) {
        double pivot = b->centroid[3 * (size_t)b->order[(lo + hi) / 2] + axis];
        int i = lo, j = hi;
        while (i <= j) {
            while (b->centroid[3 * (size_t)b->order[i] + axis] < pivot) i++;
            while (b->centroid[3 * (size_t)b->order[j] + axis] > pivot) j--;
            if (i <= j) { int t = b->order[i]; b->order[i] = b->order[j]; b->order[j] = t; i++; j--; }
        }
        if (k <= j) hi = j;
        else if (k >= i) lo = i;
        else return;
    }
}

static int build(Bvh *b, int start, int count) {
    int id = b->nnodes++;
    Node *n = &b->nodes[id];
    bounds(b, start, count, n->lo, n->hi);
    n->left = n->right = -1;
    n->start = start;
    n->count = count;
    if (count <= LEAF_SIZE) return id;

    double clo[3] = {INFINITY, INFINITY, INFINITY}, chi[3] = {-INFINITY, -INFINITY, -INFINITY};
    for (int i = start; i < start + count; i++) {
        const double *c = b->centroid + 3 * (size_t)b->order[i];
        for (int k = 0; k < 3; k++) {
            if (c[k] < clo[k]) clo[k] = c[k];
            if (c[k] > chi[k]) chi[k] = c[k];
        }
    }
    int axis = 0;
    for (int k = 1; k < 3; k++)
        if (chi[k] - clo[k] > chi[axis] - clo[axis]) axis = k;
    int nleft = count / 2;
    select_median(b, start, start + count - 1, start + nleft, axis);
    int left = build(b, start, nleft);
    int right = build(b, start + nleft, count - nleft);
    b->nodes[id].left = left;
    b->nodes[id].right = right;
    return id;
}

/* Entry distance of the ray into the box, or INFINITY if it misses it
 * before tmax. */
static double box_entry(const Node *n, const double o[3], const double inv[3], double tmax) {
    double t0 = 0.0, t1 = tmax;
    for (int k = 0; k < 3; k++) {
        double a = (n->lo[k] - o[k]) * inv[k], c = (n->hi[k] - o[k]) * inv[k];
        if (a > c) { double t = a; a = c; c = t; }
        if (a != a) a = -INFINITY; /* 0 * inf: origin on the slab plane */
        if (c != c) c = INFINITY;
        if (a > t0) t0 = a;
        if (c < t1) t1 = c;
        if (t0 > t1) return INFINITY;
    }
    return t0;
}

/* Moller-Trumbore; distance along the ray or INFINITY. */
static double hit_triangle(const double *t, const double o[3], const double d[3]) {
    double e1[3], e2[3], p[3], s[3], q[3];
    for (int k = 0; k < 3; k++) { e1[k] = t[3 + k] - t[k]; e2[k] = t[6 + k] - t[k]; }
    p[0] = d[1] * e2[2] - d[2] * e2[1];
    p[1] = d[2] * e2[0] - d[0] * e2[2];
    p[2] = d[0] * e2[1] - d[1] * e2[0];
    double det = e1[0] * p[0] + e1[1] * p[1] + e1[2] * p[2];
    if (fabs(det) < 1e-300) return INFINITY;
    double inv = 1.0 / det;
    for (int k = 0; k < 3; k++) s[k] = o[k] - t[k];
    double u = (s[0] * p[0] + s[1] * p[1] + s[2] * p[2]) * inv;
    if (u < -1e-9 || u > 1.0 + 1e-9) return INFINITY;
    q[0] = s[1] * e1[2] - s[2] * e1[1];
    q[1] = s[2] * e1[0] - s[0] * e1[2];
    q[2] = s[0] * e1[1] - s[1] * e1[0];
    double v = (d[0] * q[0] + d[1] * q[1] + d[2] * q[2]) * inv;
    if (v < -1e-9 || u + v > 1.0 + 1e-9) return INFINITY;
    return (e2[0] * q[0] + e2[1] * q[1] + e2[2] * q[2]) * inv;
}

/* For each ray i (origin origins[3i..], direction dirs[3i..]): dist[i] is
 * the distance to the nearest triangle hit farther than eps (INFINITY if
 * none) and tri[i] that triangle's index (-1 if none).
 * Returns 0, or -1 if memory ran out. */
EXPORT int rc_nearest_hits(const double *tris, int ntri, const double *origins,
                           const double *dirs, int nray, double eps,
                           double *dist, int *tri) {
    for (int i = 0; i < nray; i++) { dist[i] = INFINITY; tri[i] = -1; }
    if (ntri <= 0) return 0;
    Bvh b = {tris, malloc(sizeof(double) * 3 * (size_t)ntri),
             malloc(sizeof(int) * (size_t)ntri), malloc(sizeof(Node) * 2 * (size_t)ntri), 0};
    if (!b.centroid || !b.order || !b.nodes) {
        free(b.centroid); free(b.order); free(b.nodes);
        return -1;
    }
    for (int i = 0; i < ntri; i++) {
        b.order[i] = i;
        for (int k = 0; k < 3; k++)
            b.centroid[3 * (size_t)i + k] =
                (tris[9 * (size_t)i + k] + tris[9 * (size_t)i + 3 + k] + tris[9 * (size_t)i + 6 + k]) / 3.0;
    }
    build(&b, 0, ntri);

    for (int r = 0; r < nray; r++) {
        const double *o = origins + 3 * (size_t)r, *d = dirs + 3 * (size_t)r;
        double inv[3];
        for (int k = 0; k < 3; k++) inv[k] = 1.0 / d[k];
        double best = INFINITY;
        int best_tri = -1;
        int stack[STACK_SIZE], top = 0;
        if (box_entry(&b.nodes[0], o, inv, best) < INFINITY) stack[top++] = 0;
        while (top) {
            const Node *n = &b.nodes[stack[--top]];
            if (n->left < 0) {
                for (int i = n->start; i < n->start + n->count; i++) {
                    double t = hit_triangle(tris + 9 * (size_t)b.order[i], o, d);
                    if (t > eps && t < best) { best = t; best_tri = b.order[i]; }
                }
                continue;
            }
            double tl = box_entry(&b.nodes[n->left], o, inv, best);
            double tr = box_entry(&b.nodes[n->right], o, inv, best);
            /* Push the farther child first so the nearer one is visited next. */
            int first = n->left, second = n->right;
            double tf = tl, ts = tr;
            if (tr < tl) { first = n->right; second = n->left; tf = tr; ts = tl; }
            if (ts < INFINITY) stack[top++] = second;
            if (tf < INFINITY) stack[top++] = first;
        }
        dist[r] = best;
        tri[r] = best_tri;
    }
    free(b.centroid); free(b.order); free(b.nodes);
    return 0;
}
