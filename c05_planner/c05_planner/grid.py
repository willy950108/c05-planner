"""Grid distance fields and paths over the legal region of the robot center."""
import heapq
import math

SQ2 = math.sqrt(2.0)
NB = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
      (1, 1, SQ2), (1, -1, SQ2), (-1, 1, SQ2), (-1, -1, SQ2)]


class Grid:
    def __init__(self, field, res=0.03):
        self.f = field
        self.res = res
        self.nx = int(math.ceil(field.W / res))
        self.ny = int(math.ceil(field.H / res))
        self.free = [[field.legal((i + 0.5) * res, (j + 0.5) * res)
                      for j in range(self.ny)] for i in range(self.nx)]
        self._cache = {}
        # IR-safe mode: cells where the robot could not turn round cost more,
        # so paths stay in open ground and only pass through tight spots.
        self.w = [[1.0] * self.ny for _ in range(self.nx)]
        if getattr(field, "ir_safe", False):
            for i in range(self.nx):
                for j in range(self.ny):
                    if self.free[i][j] and field.pivot_clearance((i + 0.5) * res, (j + 0.5) * res) < 0:
                        self.w[i][j] = 2.5

    def apply_soft_margin(self, margin=0.12, weight=1.6):
        """v0.3.7: cells within `margin` of the legal edge (near any line) cost
        more, so ordinary legs keep off the walls (fewer Guard brakes); a
        bottle near a line is still reachable."""
        for i in range(self.nx):
            for j in range(self.ny):
                if self.free[i][j] and self.f.clearance((i + 0.5) * self.res, (j + 0.5) * self.res) < margin:
                    self.w[i][j] = max(self.w[i][j], weight)
        self._cache.clear()

    def cell(self, x, y):
        i = min(self.nx - 1, max(0, int(x / self.res)))
        j = min(self.ny - 1, max(0, int(y / self.res)))
        return i, j

    def center(self, c):
        return ((c[0] + 0.5) * self.res, (c[1] + 0.5) * self.res)

    def nearest_free(self, x, y, max_r=0.4):
        i0, j0 = self.cell(x, y)
        if self.free[i0][j0]:
            return (i0, j0)
        best, bd = None, 1e9
        R = int(max_r / self.res) + 1
        for di in range(-R, R + 1):
            for dj in range(-R, R + 1):
                i, j = i0 + di, j0 + dj
                if 0 <= i < self.nx and 0 <= j < self.ny and self.free[i][j]:
                    d = di * di + dj * dj
                    if d < bd:
                        bd, best = d, (i, j)
        return best

    def dist_field(self, src):
        """Dijkstra from a free cell. Cached. Returns (dist dict-of-arrays, parent)."""
        if src in self._cache:
            return self._cache[src]
        nx, ny, free = self.nx, self.ny, self.free
        INF = float("inf")
        dist = [[INF] * ny for _ in range(nx)]
        par = [[None] * ny for _ in range(nx)]
        dist[src[0]][src[1]] = 0.0
        pq = [(0.0, src[0], src[1])]
        while pq:
            d, i, j = heapq.heappop(pq)
            if d > dist[i][j]:
                continue
            for di, dj, w in NB:
                a, b = i + di, j + dj
                if 0 <= a < nx and 0 <= b < ny and free[a][b]:
                    if di and dj and not (free[i + di][j] and free[i][j + dj]):
                        continue
                    nd = d + w * 0.5 * (self.w[i][j] + self.w[a][b])
                    if nd < dist[a][b]:
                        dist[a][b] = nd
                        par[a][b] = (i, j)
                        heapq.heappush(pq, (nd, a, b))
        out = (dist, par)
        if len(self._cache) > 200:
            self._cache.pop(next(iter(self._cache)))
        self._cache[src] = out
        return out

    def distance(self, a_xy, b_xy):
        a = self.nearest_free(*a_xy)
        b = self.nearest_free(*b_xy)
        if a is None or b is None:
            return float("inf")
        dist, _ = self.dist_field(a)
        d = dist[b[0]][b[1]]
        if d == float("inf"):
            return d
        # grid steps -> meters, plus snap offsets
        ca, cb = self.center(a), self.center(b)
        return d * self.res + math.hypot(a_xy[0] - ca[0], a_xy[1] - ca[1]) \
            + math.hypot(b_xy[0] - cb[0], b_xy[1] - cb[1])

    def path(self, a_xy, b_xy):
        """Smoothed polyline of legal points from a to b (b snapped if illegal)."""
        a = self.nearest_free(*a_xy)
        b = self.nearest_free(*b_xy)
        if a is None or b is None:
            return None
        dist, par = self.dist_field(a)
        if dist[b[0]][b[1]] == float("inf"):
            return None
        cells = []
        c = b
        while c is not None:
            cells.append(c)
            c = par[c[0]][c[1]]
        cells.reverse()
        pts = [self.center(c) for c in cells]
        start = a_xy if self.f.legal(*a_xy) else pts[0]
        end = b_xy if self.f.legal(*b_xy) else pts[-1]
        pts = [start] + pts[1:-1] + [end] if len(pts) >= 2 else [start, end]
        return self.shortcut(pts)

    def shortcut(self, pts):
        if len(pts) <= 2:
            return pts
        out = [pts[0]]
        i = 0
        ir = getattr(self.f, "ir_safe", False)
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1 and (not self.f.segment_legal(pts[i], pts[j]) or
                                 (ir and j < len(pts) - 1 and
                                  self.f.pivot_clearance(*pts[j]) < 0)):
                j -= 1
            out.append(pts[j])
            i = j
        return out


def polyline_length(pts):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))
