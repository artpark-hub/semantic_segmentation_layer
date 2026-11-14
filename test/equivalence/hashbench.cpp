// Tile-map cost with the layer's TileIndex hash (x ^ (y << 1)) vs a mixed 64-bit one.
// Map shaped like the robot's: a 42 m x 24 m strip at 0.05 m, ~248k tiles kept,
// then per "mask" 12.8k pushes, and per "updateBounds" a full iteration.
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <random>
#include <unordered_map>
#include <vector>
struct T { int x, y; bool operator==(const T& o) const { return x == o.x && y == o.y; } };
struct OldH { size_t operator()(const T& c) const { return std::hash<int>()(c.x) ^ (std::hash<int>()(c.y) << 1); } };
struct NewH { size_t operator()(const T& c) const {
  uint64_t k = (uint64_t(uint32_t(c.x)) << 32) | uint32_t(c.y);
  k ^= k >> 33; k *= 0xff51afd7ed558ccdULL; k ^= k >> 33; return size_t(k); } };
struct Q { float s; int n; };
template <class H> void run(const char* name, const std::vector<T>& all, const std::vector<T>& mask) {
  using clk = std::chrono::steady_clock;
  std::unordered_map<T, Q, H> m; m.reserve(10000);
  auto t0 = clk::now();
  for (auto& t : all) { auto& q = m[t]; q.n++; }
  auto t1 = clk::now();
  double push = 0, iter = 0; long sum = 0;
  for (int r = 0; r < 10; r++) {
    auto a = clk::now();
    for (auto& t : mask) { auto it = m.find(t); if (it != m.end()) it->second.n++; else m[t].n = 1; }
    auto b = clk::now();
    for (auto& kv : m) sum += kv.second.n;
    auto c = clk::now();
    push += std::chrono::duration<double, std::milli>(b - a).count();
    iter += std::chrono::duration<double, std::milli>(c - b).count();
  }
  size_t maxb = 0; for (size_t i = 0; i < m.bucket_count(); i++) maxb = std::max(maxb, m.bucket_size(i));
  printf("%-4s tiles %zu  fill %.0f ms  per mask push(12.8k) %.2f ms  per full iterate %.2f ms  largest bucket %zu  (%ld)\n",
         name, m.size(), std::chrono::duration<double, std::milli>(t1 - t0).count(), push / 10, iter / 10, maxb, sum % 7);
}
int main() {
  std::mt19937 rng(1);
  std::vector<T> all; std::vector<T> mask;
  std::uniform_int_distribution<int> X(0, 839), Y(-240, 239);
  std::unordered_map<T, int, NewH> seen;
  while (all.size() < 248000) { T t{X(rng), Y(rng)}; if (seen.emplace(t, 1).second) all.push_back(t); }
  std::uniform_int_distribution<int> MX(700, 939), MY(-120, 119);  // newest 12 m of view
  for (int i = 0; i < 12800; i++) mask.push_back({MX(rng), MY(rng)});
  run<OldH>("old", all, mask); run<NewH>("new", all, mask);
}
