// Minimal assert-based tests (no framework). Real tests arrive with task 4.
#include <cmath>
#include <cstdio>
#include <cstdlib>

static int failures = 0;
#define CHECK(cond) do { if (!(cond)) { std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); ++failures; } } while (0)

static double shoelace(const double (*p)[2], int n) {
    double s = 0;
    for (int i = 0; i < n; ++i) s += p[i][0] * p[(i + 1) % n][1] - p[(i + 1) % n][0] * p[i][1];
    return std::fabs(s) / 2;
}

int main() {
    const double sq[4][2] = {{0, 0}, {2, 0}, {2, 3}, {0, 3}};
    CHECK(std::fabs(shoelace(sq, 4) - 6.0) < 1e-12);
    if (failures) return 1;
    std::printf("nest_tests: all passed\n");
    return 0;
}
