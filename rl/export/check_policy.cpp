// Native check of onboard_policy.h against a Python recording (rl/export_policy.py). Built with g++.
#include <cstdio>
#include <cmath>
#include "onboard_policy.h"
int main(int argc, char** argv) {
  FILE* f = std::fopen(argv[1], "r"); if (!f) { std::printf("no recording\n"); return 2; }
  char line[512]; std::fgets(line, sizeof line, f);                 // header
  fw::policy::State s; bool first = true; int n = 0; double worst = 0;
  float th0, th1, base, duty, th0r, th1r;
  while (std::fscanf(f, "%f,%f,%f,%f,%f,%f", &th0r, &th1r, &th0, &th1, &base, &duty) == 6) {
    if (first) { fw::policy::reset(s, th0r, th1r); first = false; }
    const float d = fw::policy::step(s, th0, th1, base);
    worst = std::fmax(worst, std::fabs(d - duty)); ++n;
  }
  std::printf("%d ticks, worst duty difference %.2e\n", n, worst);
  return worst < 1e-4 ? 0 : 1;
}
