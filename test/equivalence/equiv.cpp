// Same synthetic drive through the old tile map + full walk and the new tile map +
// changed-only drawing; the two layer grids must match cell for cell every cycle.
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <iterator>
#include <memory>
#include <mutex>
#include <random>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>
#include "old_tm.hpp"
#include "new_tm.hpp"

struct Grid {  // Costmap2D's index maths and updateOrigin, enough for this test
  double ox, oy, res; int nx, ny; std::vector<uint8_t> c;
  Grid(double ox_, double oy_, double r, int nx_, int ny_) : ox(ox_), oy(oy_), res(r), nx(nx_), ny(ny_), c(size_t(nx_) * ny_, 0) {}
  bool w2m(double wx, double wy, unsigned& mx, unsigned& my) const {
    if (wx < ox || wy < oy) return false;
    mx = unsigned((wx - ox) / res); my = unsigned((wy - oy) / res);
    return int(mx) < nx && int(my) < ny;
  }
  void updateOrigin(double nox, double noy) {
    int cx = int((nox - ox) / res), cy = int((noy - oy) / res);
    std::vector<uint8_t> n(c.size(), 0);
    for (int y = 0; y < ny; y++) for (int x = 0; x < nx; x++) {
      int sx = x + cx, sy = y + cy;
      if (sx >= 0 && sy >= 0 && sx < nx && sy < ny) n[size_t(y) * nx + x] = c[size_t(sy) * nx + sx];
    }
    c.swap(n); ox += cx * res; oy += cy * res;
  }
};
struct Cost { uint8_t base, max, conf; int samples; };
Cost costFor(int cid) { return Cost{uint8_t(cid * 10), uint8_t(std::min(254, 100 + cid * 20)), 100, 1 + cid % 3}; }
template <class TM, class Q> void draw(Grid& g, TM& tm, int ix, int iy, const Q& q) {
  if (q.empty()) return;
  auto w = tm.indexToWorld(ix, iy); unsigned mx, my;
  if (!g.w2m(w.x, w.y, mx, my)) return;
  Cost p = costFor(q.getClassId());
  g.c[size_t(my) * g.nx + mx] = (int(q.size()) >= p.samples && q.getConfidenceSum() / q.size() > p.conf) ? p.max : p.base;
}
using clk = std::chrono::steady_clock;
double ms(clk::time_point a, clk::time_point b) { return std::chrono::duration<double, std::milli>(b - a).count(); }

int main(int argc, char** argv) {
  const double res = 0.05, decay = 30.0, range = 12.0;
  const bool rolling = argc > 1 && std::string(argv[1]) == "rolling";
  oldv::SegmentationTileMap A(res, decay); newv::SegmentationTileMap B(res, decay);
  Grid gA = rolling ? Grid(-4, -4, res, 160, 160) : Grid(-20, -60, res, 2400, 2400);
  Grid gB = gA;
  std::mt19937 rng(7); std::uniform_real_distribution<double> U(0, 1);
  double x = 0, y = 0, yaw = 0, v = 1.4;
  bool first = true; double pdx = 0, pdy = 0; int skips = 0; long skipped = 0; long stale_diff = 0; long mismatched_cycles = 0, cycles = 0, maxbad = 0;
  double tBp = 0, tA = 0, tB = 0, tpA = 0, tpB = 0; size_t maxtiles = 0;
  for (int k = 0; k < 20 * 75; k++) {  // 75 s at 20 Hz ticks
    double t = 1000.0 + k * 0.05;
    x += v * 0.05 * std::cos(yaw); y += v * 0.05 * std::sin(yaw);
    if (t > 1020 && t < 1035) yaw += 0.05 * 0.25;  // a long bend
    if (k % 5 == 0) {  // a mask at 4 Hz
      std::unordered_map<long long, int> seen;
      std::vector<std::pair<std::pair<int,int>, int>> obs;
      for (int i = 0; i < 40000; i++) {
        double r = 0.5 + (range - 0.5) * std::sqrt(U(rng)), a = yaw + (U(rng) - 0.5) * 1.6;
        double wx = x + r * std::cos(a), wy = y + r * std::sin(a);
        int ix = int(std::floor(wx / res)), iy = int(std::floor(wy / res));
        long long key = (long long)ix * 1000003LL + iy;
        if (seen.count(key)) continue; seen[key] = 1;
        double lat = -std::sin(yaw) * (wx - x) + std::cos(yaw) * (wy - y);  // road across, kerbs at +-3 m
        int cid = std::fabs(std::fabs(lat) - 3.0) < 0.15 ? 6 : (std::fabs(lat) > 3 ? 2 : 0);
        if (U(rng) < 0.05) cid = int(U(rng) * 8);
        obs.push_back({{ix, iy}, cid});
      }
      auto a0 = clk::now();
      A.purgeOldObservations(t);
      for (auto& o : obs) { oldv::TileObservation ob{uint8_t(o.second), 255.f, t}; oldv::TileIndex id{o.first.first, o.first.second}; A.pushObservation(ob, id, o.second == 6); }
      auto a1 = clk::now();
      B.purgeOldObservations(t);
      for (auto& o : obs) { newv::TileObservation ob{uint8_t(o.second), 255.f, t}; newv::TileIndex id{o.first.first, o.first.second}; B.pushObservation(ob, id, o.second == 6); }
      auto a2 = clk::now();
      tpA += ms(a0, a1); tpB += ms(a1, a2);
    }
    if (k % 4 == 0) {  // updateBounds at 5 Hz
      double tb = t + 0.01;
      if (rolling) { gA.updateOrigin(x - 4, y - 4); gB.updateOrigin(x - 4, y - 4); }
      auto b0 = clk::now();
      A.purgeOldObservations(tb);
      for (auto& tile : A) draw(gA, A, tile.first.x, tile.first.y, tile.second);
      auto b1 = clk::now();
      // The layer skips a buffer whose mask is being written (at most 3 updates
      // in a row); here 30% of updates at random, after the first.
      bool skip = !first && skips < 3 && U(rng) < 0.3;
      if (skip) { skips++; if (rolling) { /* window moved, nothing drawn */ } tA += ms(b0, b1); cycles++; skipped++; continue; }
      skips = 0;
      B.purgeOldObservations(tb);
      auto bp = clk::now(); tBp += ms(b1, bp);
      if (first) { for (auto& tile : B) draw(gB, B, tile.first.x, tile.first.y, tile.second); B.clearDirty(); }
      else if (rolling) {
        std::vector<newv::TileIndex> ch; B.takeDirty(ch);
        auto wlo = B.worldToIndex(gB.ox, gB.oy), whi = B.worldToIndex(gB.ox + gB.nx * res, gB.oy + gB.ny * res);
        for (auto& id : ch) {
          if (id.x < wlo.x - 1 || id.x > whi.x + 1 || id.y < wlo.y - 1 || id.y > whi.y + 1) continue;
          if (auto* q = B.find(id)) draw(gB, B, id.x, id.y, *q);
        }
        auto rect = [&](double x0, double y0, double x1, double y1) {
          auto lo = B.worldToIndex(x0, y0), hi = B.worldToIndex(x1, y1);
          for (int ix = lo.x - 1; ix <= hi.x + 1; ix++) for (int iy = lo.y - 1; iy <= hi.y + 1; iy++)
            if (auto* q = B.find(newv::TileIndex{ix, iy})) draw(gB, B, ix, iy, *q);
        };
        double ox = gB.ox, oy = gB.oy, w = gB.nx * res, h = gB.ny * res;
        if (std::fabs(ox - pdx) >= w || std::fabs(oy - pdy) >= h) rect(ox, oy, ox + w, oy + h);
        else {
          if (ox < pdx) rect(ox, oy, pdx, oy + h);
          if (ox > pdx) rect(pdx + w, oy, ox + w, oy + h);
          if (oy < pdy) rect(ox, oy, ox + w, pdy);
          if (oy > pdy) rect(ox, pdy + h, ox + w, oy + h);
        }
      } else {
        std::vector<newv::TileIndex> ch; B.takeDirty(ch);
        for (auto& id : ch) if (auto* q = B.find(id)) draw(gB, B, id.x, id.y, *q);
      }
      auto b2 = clk::now();
      pdx = gB.ox; pdy = gB.oy;
      first = false; tA += ms(b0, b1); tB += ms(b1, b2); cycles++;
      // Cells of tiles still in the map must match exactly. Cells whose tile has
      // expired keep whatever was last drawn into them (the layer never clears
      // them), so they depend on update timing and are counted apart.
      std::vector<char> live(gA.c.size(), 0);
      for (auto& tile : A) { auto w = A.indexToWorld(tile.first.x, tile.first.y); unsigned mx, my;
        if (!tile.second.empty() && gA.w2m(w.x, w.y, mx, my)) live[size_t(my) * gA.nx + mx] = 1; }
      long bad = 0;
      for (size_t i = 0; i < gA.c.size(); i++) { if (gA.c[i] != gB.c[i]) { if (live[i]) bad++; else stale_diff++; } }
      if (bad) mismatched_cycles++; maxbad = std::max(maxbad, bad);
      maxtiles = std::max(maxtiles, size_t(A.size()));
      if (A.size() != B.size()) { printf("tile count differs at %.2f: %d vs %d\n", t, A.size(), B.size()); return 1; }
    }
  }
  printf("%s: %ld updateBounds cycles (%ld skipped by new), %ld drawn cycles with a differing cell of a live tile (max %ld cells); up to %zu tiles\n",
         rolling ? "rolling 8x8 m" : "static 120x120 m", cycles, skipped, mismatched_cycles, maxbad, maxtiles);
  printf("  per mask (purge+push): old %.2f ms, new %.2f ms;  per updateBounds (purge+draw): old %.2f ms, new %.2f ms\n",
         tpA / (1500 / 5), tpB / (1500 / 5), tA / cycles, tB / cycles);
  printf("  of which new purge %.2f ms; differing cells of expired tiles (timing-dependent): %ld cell-updates\n", tBp / cycles, stale_diff);
  return mismatched_cycles ? 1 : 0;
}
