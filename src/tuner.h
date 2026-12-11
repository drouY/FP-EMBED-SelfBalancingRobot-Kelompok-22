// Auto-tuner: change one setting per run, keep it only if the run scored better.
#pragma once
#include <math.h>

struct Tuner {
  static const int N = 4;                        // 0=sp 1=kp 2=kd 3=ki
  float best[N], trial[N], step[N];
  float bestScore;
  int i, dir, rejects, count;
  bool baseline;

  void start(const float *now) {
    const float s[N] = {1.0f, 4.0f, 0.2f, 15.0f};
    for (int k = 0; k < N; k++) { best[k] = trial[k] = now[k]; step[k] = s[k]; }
    bestScore = -1e9f; i = 0; dir = 1; rejects = count = 0; baseline = true;
  }

  static float limit(int k, float v) {
    const float lo[N] = {-20, 0, 0, 0}, hi[N] = {20, 100, 10, 300};
    return v < lo[k] ? lo[k] : (v > hi[k] ? hi[k] : v);
  }

  // Longer is better; shaking and one-sided driving count against it
  static float score(float seconds, float rms, float meanOut) {
    return seconds - 0.05f * rms - fabsf(meanOut);
  }

  // Report the score of the run that used trial[]. Fills trial[] for the next run.
  // fallDir: +1 fell forward, -1 fell backward. Returns true if the run was kept.
  bool report(float sc, int fallDir) {
    count++;
    bool kept = false;
    if (baseline) {
      bestScore = sc; baseline = false; kept = true;
      dir = fallDir > 0 ? -1 : 1;
    } else if (sc > bestScore + 0.15f) {
      bestScore = sc; kept = true; rejects = 0;
      for (int k = 0; k < N; k++) best[k] = trial[k];
      step[i] *= 1.2f; i = (i + 1) % N; dir = 1;
    } else {
      rejects++;
      if (dir == 1) dir = -1;
      else { dir = 1; step[i] *= 0.7f; i = (i + 1) % N; }
      if (i == 0 && fallDir > 0) dir = -1;
    }
    for (int k = 0; k < N; k++) trial[k] = best[k];
    // after many failures, re-test the best: it may have been a lucky release
    if (rejects >= 8) { rejects = 0; baseline = true; return kept; }
    for (int tries = 0; tries < 2 * N; tries++) {
      trial[i] = limit(i, best[i] + dir * step[i]);
      if (trial[i] != best[i]) break;
      dir = -dir;                                // already at a limit (e.g. ki = 0)
    }
    return kept;
  }
};
