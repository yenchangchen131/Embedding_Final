// Desktop test of stereo_fit.h on the throws from sim_throws.py (design doc 5.5; week 4 gate:
// landing error <= 10 cm with what is known 0.35 s after release).
//
//   cc -O2 -std=c++17 -o fit_test fit_test.cpp -lstdc++ -lm && ./fit_test
//
// Feeds each throw's observations in the order they reach the main board, solves after each one
// once both cameras have one and there are 4 in all (the design's start condition), and reports
// the landing error of the estimate in hand at 0.35 s after release and of the last estimate.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <algorithm>
#include <vector>

#include "../cameras.h"
#include "../stereo_fit.h"

struct Row {
  int cam;
  float tCap, tAvail, u, v;
};

static void report(const char *name, std::vector<float> e) {
  if (e.empty()) {
    printf("%-34s no estimates\n", name);
    return;
  }
  std::sort(e.begin(), e.end());
  auto pct = [&](float p) { return e[(size_t)(p * (e.size() - 1))]; };
  int under10 = std::count_if(e.begin(), e.end(), [](float x) { return x <= 10; });
  printf("%-34s n %4zu  median %5.1f  p90 %5.1f  max %6.1f cm  <=10 cm %5.1f%%\n", name, e.size(),
         pct(0.5f), pct(0.9f), e.back(), 100.0f * under10 / e.size());
}

int main(int argc, char **argv) {
  float deadline = argc > 1 ? atof(argv[1]) : 0.35f;
  FILE *f = fopen("throws.csv", "r");
  FILE *ft = fopen("truth.csv", "r");
  if (!f || !ft) {
    fprintf(stderr, "run sim_throws.py first\n");
    return 1;
  }
  char line[256];
  std::vector<std::vector<Row>> throws;
  fgets(line, sizeof line, f);
  while (fgets(line, sizeof line, f)) {
    int i;
    Row r;
    if (sscanf(line, "%d,%d,%f,%f,%f,%f", &i, &r.cam, &r.tCap, &r.tAvail, &r.u, &r.v) != 6)
      continue;
    if ((int)throws.size() <= i) throws.resize(i + 1);
    throws[i].push_back(r);
  }
  std::vector<float> xs, ys, ts;
  fgets(line, sizeof line, ft);
  while (fgets(line, sizeof line, ft)) {
    int i;
    float x, y, t;
    if (sscanf(line, "%d,%f,%f,%f", &i, &x, &y, &t) != 4) continue;
    xs.push_back(x);
    ys.push_back(y);
    ts.push_back(t);
  }
  throws.resize(xs.size());

  fit::Camera cam[2] = {camcfg::cameraA(), camcfg::cameraB()};
  fit::ParabolaFit pf;
  std::vector<float> atDeadline, last, firstTime;
  int noneByDeadline = 0;
  for (size_t i = 0; i < throws.size(); i++) {
    auto &obs = throws[i];
    std::sort(obs.begin(), obs.end(),
              [](const Row &a, const Row &b) { return a.tAvail < b.tAvail; });
    pf.clear();
    bool haveDeadline = false, haveAny = false;
    float eDeadline = 0, eLast = 0;
    for (const Row &r : obs) {
      fit::Obs o = {r.tCap, cam[r.cam].c, fit::ray(cam[r.cam], r.u, r.v), (uint8_t)r.cam};
      pf.add(o);
      if (pf.size() < 4 || pf.cameras() != 3) continue;
      fit::Result res = pf.solve();
      if (!res.ok) continue;
      float e = hypotf(res.xLand - xs[i], res.yLand - ys[i]) * 100;
      if (!haveAny) firstTime.push_back(r.tAvail);
      haveAny = true;
      if (r.tAvail <= deadline) {
        eDeadline = e;
        haveDeadline = true;
      }
      eLast = e;
    }
    if (haveDeadline) atDeadline.push_back(eDeadline);
    else noneByDeadline++;
    if (haveAny) last.push_back(eLast);
  }
  char name[64];
  snprintf(name, sizeof name, "landing error at %.2f s", deadline);
  report(name, atDeadline);
  report("landing error, last estimate", last);
  if (noneByDeadline) printf("%d throws had no estimate by %.2f s\n", noneByDeadline, deadline);
  std::sort(firstTime.begin(), firstTime.end());
  if (!firstTime.empty())
    printf("first estimate at %.3f s after release (median)\n", firstTime[firstTime.size() / 2]);
  return 0;
}
