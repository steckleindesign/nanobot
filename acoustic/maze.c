// Grid maze search for finish_route.py: Dijkstra over L layers x H x W cells.
// build: gcc -O2 -shared -fPIC -o maze.so maze.c
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

typedef struct { uint32_t cost; uint32_t node; } HE;
static HE *heap; static size_t hn, hcap;
static void hpush(uint32_t c, uint32_t n) {
    if (hn == hcap) { hcap *= 2; heap = realloc(heap, hcap * sizeof(HE)); }
    size_t i = hn++;
    while (i) { size_t p = (i - 1) / 2; if (heap[p].cost <= c) break; heap[i] = heap[p]; i = p; }
    heap[i].cost = c; heap[i].node = n;
}
static HE hpop(void) {
    HE top = heap[0], last = heap[--hn];
    size_t i = 0;
    for (;;) {
        size_t a = 2 * i + 1; if (a >= hn) break;
        if (a + 1 < hn && heap[a + 1].cost < heap[a].cost) a++;
        if (heap[a].cost >= last.cost) break;
        heap[i] = heap[a]; i = a;
    }
    heap[i] = last;
    return top;
}

// blocked, extra, src, dst: L*H*W bytes. viaok: H*W bytes, 0 = no via here, else a multiplier on viacost. out: node indices from dst back to src.
// returns path length, 0 if no path, -1 if out too small.
int route(int L, int H, int W, const uint8_t *blocked, const uint8_t *viaok, const uint8_t *extra,
          const uint8_t *src, const uint8_t *dst, int viacost, int32_t *out, int maxout, uint32_t *cost_out) {
    size_t HW = (size_t)H * W, N = HW * L;
    uint32_t *dist = malloc(N * sizeof(uint32_t));
    uint8_t *prev = malloc(N);
    memset(dist, 0xff, N * sizeof(uint32_t));
    hcap = 1 << 20; hn = 0; heap = malloc(hcap * sizeof(HE));
    for (size_t i = 0; i < N; i++) if (src[i]) { dist[i] = 0; prev[i] = 255; hpush(0, (uint32_t)i); }
    static const int dx[8] = {1, -1, 0, 0, 1, 1, -1, -1}, dy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    long found = -1;
    while (hn) {
        HE e = hpop();
        uint32_t n = e.node;
        if (e.cost != dist[n]) continue;
        if (dst[n]) { found = n; break; }
        int l = n / HW; size_t c = n % HW; int y = c / W, x = c % W;
        for (int k = 0; k < 8; k++) {
            int nx = x + dx[k], ny = y + dy[k];
            if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
            size_t m = (size_t)l * HW + (size_t)ny * W + nx;
            if (blocked[m] && !dst[m]) continue;
            if (k >= 4) {   // no corner cutting
                if (blocked[(size_t)l * HW + (size_t)y * W + nx] || blocked[(size_t)l * HW + (size_t)ny * W + x]) continue;
            }
            uint32_t nc = e.cost + (k < 4 ? 10 : 14) + extra[m];
            if (nc < dist[m]) { dist[m] = nc; prev[m] = k; hpush(nc, (uint32_t)m); }
        }
        if (viaok[c]) {
            for (int l2 = 0; l2 < L; l2++) {
                if (l2 == l) continue;
                size_t m = (size_t)l2 * HW + c;
                if (blocked[m] && !dst[m]) continue;
                uint32_t nc = e.cost + (uint32_t)viacost * viaok[c];
                if (nc < dist[m]) { dist[m] = nc; prev[m] = 16 + l; hpush(nc, (uint32_t)m); }
            }
        }
    }
    int len = 0;
    if (found >= 0) {
        *cost_out = dist[found];
        size_t n = found;
        for (;;) {
            if (len >= maxout) { len = -1; break; }
            out[len++] = (int32_t)n;
            uint8_t p = prev[n];
            if (p == 255) break;
            if (p >= 16) { n = (size_t)(p - 16) * HW + n % HW; }
            else { n = n - (size_t)dy[p] * W - dx[p]; }
        }
    }
    free(dist); free(prev); free(heap);
    return len;
}
