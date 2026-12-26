// The heavy loops of pack.py. Built on first use: cc -O3 -march=native -ffast-math -shared -fPIC -o pack.so pack.c -lm
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

typedef struct { float d; int i; } Near;
static int nearer(const void *a, const void *b) { float x = ((Near *)a)->d, y = ((Near *)b)->d; return (x > y) - (x < y); }

/* Splatting front to back with the maths of the web shader: 0.3 px of blur, a cut at `cut` standard deviations.
 * x: centres in the camera's frame (z forward), c: covariances there (xx xy xz yy yz zz), f: focal length in pixels.
 * img, T: colour so far and how much still shines through. hit: the largest share each splat has in any pixel.
 * px, id, wt: every single contribution instead, for solving for colours. Returns how many. */
long splat(int n, const float *x, const float *c, const float *rgb, const float *al, float f, float cx, float cy, int W, int H, const float *zmax, float cut,
           float *img, float *T, float *hit, int *px, int *id, float *wt, long cap) {
  Near *o = malloc(sizeof(Near) * n);
  int m = 0;
  long N = 0;
  for (int i = 0; i < n; i++) if (x[3 * i + 2] > 0.02f) { o[m].d = x[3 * i + 2]; o[m++].i = i; }
  qsort(o, m, sizeof(Near), nearer);
  for (int q = 0; q < m; q++) {
    int i = o[q].i;
    const float *p = x + 3 * i, *C = c + 6 * i;
    float iz = 1 / p[2], s = f * iz, u = -s * p[0] * iz, v = -s * p[1] * iz;
    float a = s * s * C[0] + 2 * s * u * C[2] + u * u * C[5], d = s * s * C[3] + 2 * s * v * C[4] + v * v * C[5], b = s * s * C[1] + s * v * C[2] + s * u * C[4] + u * v * C[5];
    float sharp = a * d - b * b;
    a += 0.3f; d += 0.3f;
    float det = a * d - b * b, A = al[i] * sqrtf(fmaxf(0, sharp) / det);
    if (A < 0.002f || fabsf(s * p[0]) > 1.4f * cx || fabsf(s * p[1]) > 1.4f * cy) continue;
    float X = s * p[0] + cx, Y = s * p[1] + cy, rx = cut * sqrtf(a), ry = cut * sqrtf(d);
    int x0 = (int)ceilf(X - rx - 0.5f), x1 = (int)floorf(X + rx - 0.5f), y0 = (int)ceilf(Y - ry - 0.5f), y1 = (int)floorf(Y + ry - 0.5f);
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 >= W) x1 = W - 1;
    if (y1 >= H) y1 = H - 1;
    float ia = d / det, ib = -b / det, ic = a / det, c2 = cut * cut, best = 0;
    for (int yy = y0; yy <= y1; yy++) for (int xx = x0; xx <= x1; xx++) {
      int k = yy * W + xx;
      float t = T[k];
      if (t < 0.004f || (zmax && p[2] > zmax[k])) continue;
      float dx = xx + 0.5f - X, dy = yy + 0.5f - Y, r = ia * dx * dx + 2 * ib * dx * dy + ic * dy * dy;
      if (r > c2) continue;
      float g = A * expf(-0.5f * r);
      if (g < 0.002f) continue;
      float w = t * g;
      T[k] = t * (1 - g);
      if (w > best) best = w;
      if (img) for (int j = 0; j < 3; j++) img[3 * k + j] += w * rgb[3 * i + j];
      if (px && N < cap) { px[N] = k; id[N] = i; wt[N] = w; }
      N++;
    }
    if (hit && best > hit[i]) hit[i] = best;
  }
  free(o);
  return N;
}
void to_pixels(long N, const int *px, const int *id, const float *w, const float *c, float *img) { for (long j = 0; j < N; j++) for (int k = 0; k < 3; k++) img[3 * px[j] + k] += w[j] * c[3 * id[j] + k]; }
void to_splats(long N, const int *px, const int *id, const float *w, const float *img, float *g) { for (long j = 0; j < N; j++) for (int k = 0; k < 3; k++) g[3 * id[j] + k] += w[j] * img[3 * px[j] + k]; }

/* Flat faces with a picture: two triangles each, nearest one wins. v: corners in the camera's frame, uv: places on the picture. */
void faces(int n, const float *v, const float *uv, const float *col, const uint8_t *tex, int tw, int th, float f, float cx, float cy, int W, int H, float back, float *img, float *z) {
  for (int i = 0; i < n; i++) for (int t = 0; t < 2; t++) {
    int id[3] = {0, 1 + t, 2 + t};
    float X[3], Y[3], Z[3], U[3], V[3];
    for (int j = 0; j < 3; j++) { const float *p = v + 12 * i + 3 * id[j]; Z[j] = 1 / p[2]; X[j] = f * p[0] * Z[j] + cx; Y[j] = f * p[1] * Z[j] + cy; U[j] = uv[8 * i + 2 * id[j]] * Z[j]; V[j] = uv[8 * i + 2 * id[j] + 1] * Z[j]; }
    float D = (X[1] - X[0]) * (Y[2] - Y[0]) - (X[2] - X[0]) * (Y[1] - Y[0]);
    if (fabsf(D) < 1e-6f) continue;
    float lx = fminf(X[0], fminf(X[1], X[2])), hx = fmaxf(X[0], fmaxf(X[1], X[2])), ly = fminf(Y[0], fminf(Y[1], Y[2])), hy = fmaxf(Y[0], fmaxf(Y[1], Y[2]));
    int x0 = lx < 0 ? 0 : (int)lx, x1 = hx > W - 1 ? W - 1 : (int)hx, y0 = ly < 0 ? 0 : (int)ly, y1 = hy > H - 1 ? H - 1 : (int)hy;
    for (int y = y0; y <= y1; y++) for (int x = x0; x <= x1; x++) {
      float px = x + 0.5f, py = y + 0.5f, b = ((px - X[0]) * (Y[2] - Y[0]) - (X[2] - X[0]) * (py - Y[0])) / D, c = ((X[1] - X[0]) * (py - Y[0]) - (px - X[0]) * (Y[1] - Y[0])) / D, a = 1 - b - c;
      if (a < -1e-4f || b < -1e-4f || c < -1e-4f) continue;
      float d = 1 / (a * Z[0] + b * Z[1] + c * Z[2]);
      int k = y * W + x;
      if (d * (1 + back) >= z[k]) continue;
      z[k] = d * (1 + back);
      float uu = (a * U[0] + b * U[1] + c * U[2]) * d * tw - 0.5f, vv = (a * V[0] + b * V[1] + c * V[2]) * d * th - 0.5f;
      int iu = (int)floorf(uu), iv = (int)floorf(vv);
      float fu = uu - iu, fv = vv - iv;
      for (int q = 0; q < 3; q++) {
        float s = 0;
        for (int m = 0; m < 4; m++) { int p = iu + (m & 1), r = iv + (m >> 1); p = p < 0 ? 0 : p >= tw ? tw - 1 : p; r = r < 0 ? 0 : r >= th ? th - 1 : r; s += ((m & 1) ? fu : 1 - fu) * ((m >> 1) ? fv : 1 - fv) * tex[3 * (r * tw + p) + q]; }
        img[3 * k + q] = s / 255 * col[3 * i + q];
      }
    }
  }
}

/* Keep points in the given order unless one that was kept already is closer than r and belongs to the same group. */
int spread(int n, const float *x, const int *group, const int *order, float r, int *keep) {
  int B = 1 << 20, *head = malloc(4 * B), *next = malloc(4 * n), k = 0;
  for (int i = 0; i < B; i++) head[i] = -1;
#define CELL(a, b, c) ((unsigned)((a) * 73856093 ^ (b) * 19349663 ^ (c) * 83492791) & (B - 1))
  for (int q = 0; q < n; q++) {
    int i = order[q], ok = 1;
    const float *p = x + 3 * i;
    int a = (int)floorf(p[0] / r), b = (int)floorf(p[1] / r), c = (int)floorf(p[2] / r);
    for (int d = 0; d < 27 && ok; d++) for (int j = head[CELL(a + d % 3 - 1, b + d / 3 % 3 - 1, c + d / 9 - 1)]; j >= 0; j = next[j]) {
      if (group[j] != group[i]) continue;
      float u = x[3 * j] - p[0], v = x[3 * j + 1] - p[1], w = x[3 * j + 2] - p[2];
      if (u * u + v * v + w * w < r * r) { ok = 0; break; }
    }
    if (ok) { unsigned h = CELL(a, b, c); next[i] = head[h]; head[h] = i; keep[k++] = i; }
  }
  free(head); free(next);
  return k;
}

/* Fewer splats that look the same: merge, again and again, the two neighbours whose union changes the mixture least
 * (Runnalls' upper bound on the Kullback-Leibler divergence), with a price on different colours. */
#define NB 14
typedef struct { double x[3], c[6], w, L, od; float rgb[3]; int group, alive, ver, nn, nb[NB]; } Blob;   // od: optical depth times area
typedef struct { double cost; int i, j, vi, vj; } Pair;
static Blob *S;
static Pair *heap;
static long hn, hcap;
static double fog, price;
static double det3(const double *c, double e) { double a = c[0] + e, d = c[3] + e, f = c[5] + e; return a * (d * f - c[4] * c[4]) - c[1] * (c[1] * f - c[4] * c[2]) + c[2] * (c[1] * c[4] - d * c[2]); }
static double area(const double *c) { double m = c[0] * c[3] - c[1] * c[1] + c[0] * c[5] - c[2] * c[2] + c[3] * c[5] - c[4] * c[4]; return sqrt(m > 1e-30 ? m : 1e-30); }
static void both(const Blob *a, const Blob *b, Blob *m) {
  double w = a->w + b->w, p = a->w / w, q = b->w / w, d[3];
  for (int k = 0; k < 3; k++) { d[k] = a->x[k] - b->x[k]; m->x[k] = p * a->x[k] + q * b->x[k]; m->rgb[k] = p * a->rgb[k] + q * b->rgb[k]; }
  for (int i = 0, t = 0; i < 3; i++) for (int j = i; j < 3; j++, t++) m->c[t] = p * a->c[t] + q * b->c[t] + p * q * d[i] * d[j];
  m->w = w;
}
static void offer(int i, int j) {
  Blob m, *a = S + i, *b = S + j;
  both(a, b, &m);
  double k = m.w * 0.5 * log(det3(m.c, fog)) - a->w * a->L - b->w * b->L, dc = 0;
  for (int q = 0; q < 3; q++) dc += (a->rgb[q] - b->rgb[q]) * (a->rgb[q] - b->rgb[q]);
  if (hn >= hcap) { hcap *= 2; heap = realloc(heap, hcap * sizeof(Pair)); }
  Pair e = {k + price * a->w * b->w / m.w * dc, i, j, a->ver, b->ver};
  long at = hn++;
  while (at) { long up = (at - 1) / 2; if (heap[up].cost <= e.cost) break; heap[at] = heap[up]; at = up; }
  heap[at] = e;
}
static Pair best(void) {
  Pair r = heap[0], e = heap[--hn];
  long k = 0;
  for (;;) { long c = 2 * k + 1; if (c >= hn) break; if (c + 1 < hn && heap[c + 1].cost < heap[c].cost) c++; if (heap[c].cost >= e.cost) break; heap[k] = heap[c]; k = c; }
  heap[k] = e;
  return r;
}
int reduce(int n, double *x, double *c, float *rgb, float *al, const int *group, const float *seen, const int *nbr, int K, int target, double eps, double colour, int *keep) {
  fog = eps * eps; price = colour;
  S = calloc(n, sizeof(Blob)); hcap = (long)n * K + 1024; heap = malloc(hcap * sizeof(Pair)); hn = 0;
  for (int i = 0; i < n; i++) {
    Blob *a = S + i;
    memcpy(a->x, x + 3 * i, 24); memcpy(a->c, c + 6 * i, 48); memcpy(a->rgb, rgb + 3 * i, 12);
    double A = area(a->c), o = al[i] > 0.995 ? 0.995 : al[i];
    a->od = -log(1 - o) * A; a->w = o * A * seen[i] / fog + 1e-9; a->L = 0.5 * log(det3(a->c, fog)); a->group = group[i]; a->alive = 1;
  }
  for (int i = 0; i < n; i++) for (int k = 0; k < K; k++) { int j = nbr[i * K + k]; if (j >= 0 && j < n && j != i && S[j].group == S[i].group && S[i].nn < NB) S[i].nb[S[i].nn++] = j; }
  for (int i = 0; i < n; i++) for (int k = 0; k < S[i].nn; k++) offer(i, S[i].nb[k]);
  for (int left = n; left > target && hn;) {
    Pair e = best();
    Blob *a = S + e.i, *b = S + e.j;
    if (!a->alive || !b->alive || a->ver != e.vi || b->ver != e.vj) continue;
    Blob m = *a;
    both(a, b, &m);
    m.od = a->od + b->od; m.L = 0.5 * log(det3(m.c, fog)); m.ver = a->ver + 1; m.nn = 0;
    int t[2 * NB], nt = 0;
    double D[2 * NB];
    for (int q = 0; q < 2; q++) { Blob *z = q ? b : a; for (int k = 0; k < z->nn; k++) {                   // the neighbours of both, nearest first
      int j = z->nb[k], seen_ = j == e.i || j == e.j || !S[j].alive;
      for (int u = 0; u < nt; u++) seen_ |= t[u] == j;
      if (seen_) continue;
      double d = 0;
      for (int u = 0; u < 3; u++) d += (S[j].x[u] - m.x[u]) * (S[j].x[u] - m.x[u]);
      int v = nt++ - 1;
      while (v >= 0 && D[v] > d) { D[v + 1] = D[v]; t[v + 1] = t[v]; v--; }
      D[v + 1] = d; t[v + 1] = j;
    } }
    for (int u = 0; u < nt && u < NB; u++) m.nb[m.nn++] = t[u];
    b->alive = 0; b->ver++; *a = m; left--;
    for (int k = 0; k < m.nn; k++) {
      Blob *z = S + m.nb[k];
      int found = 0;
      for (int u = 0; u < z->nn; u++) if (z->nb[u] == e.j || z->nb[u] == e.i) { if (!found) { z->nb[u] = e.i; found = 1; } else { z->nb[u] = z->nb[--z->nn]; u--; } }
      if (!found && z->nn < NB) z->nb[z->nn++] = e.i;
      offer(e.i, m.nb[k]);
    }
  }
  int m = 0;
  for (int i = 0; i < n; i++) if (S[i].alive) { Blob *a = S + i; memcpy(x + 3 * i, a->x, 24); memcpy(c + 6 * i, a->c, 48); memcpy(rgb + 3 * i, a->rgb, 12); al[i] = 1 - exp(-a->od / area(a->c)); keep[m++] = i; }
  free(S); free(heap);
  return m;
}
