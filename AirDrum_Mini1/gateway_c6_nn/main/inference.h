#pragma once
#include <math.h>
#include "model.h"
#define WN 48
#define CENTER 31
#define RADIUS 8
#define COOLDOWN 60

static inline void ad_features(const float w[WN][10], float f[NN_IN]) {
    for (int b = 0; b < 4; b++) {
        for (int j = 0; j < 6; j++) {
            float s = 0.f;
            for (int i = b * 12; i < (b + 1) * 12; i++) s += w[i][j] / 32768.f;
            f[b * 6 + j] = s / 12.f;
        }
    }
    for (int j = 0; j < 6; j++) {
        float lo = w[0][j] / 32768.f, hi = lo, sum = 0.f;
        for (int i = 0; i < WN; i++) {
            float v = w[i][j] / 32768.f;
            lo = fminf(lo, v);
            hi = fmaxf(hi, v);
            sum += v;
        }
        float m = sum / WN, var = 0.f;
        for (int i = 0; i < WN; i++) {
            float d = w[i][j] / 32768.f - m;
            var += d * d;
        }
        f[24 + j] = lo;
        f[30 + j] = hi;
        f[36 + j] = sqrtf(var / WN);
    }
#if defined(NN_SPATIAL) && NN_SPATIAL
    float sc = w[CENTER][6] < 0.f ? -1.f : 1.f;
    float s0 = w[0][6] < 0.f ? -1.f : 1.f;
    float s1 = w[WN - 1][6] < 0.f ? -1.f : 1.f;
    for (int k = 0; k < 4; k++) {
        float qsum = 0.f;
        for (int i = 0; i < WN; i++) {
            float si = w[i][6] < 0.f ? -1.f : 1.f;
            qsum += si * w[i][6 + k];
        }
        f[42 + k] = sc * w[CENTER][6 + k];
        f[46 + k] = qsum / WN;
        f[50 + k] = s1 * w[WN - 1][6 + k] - s0 * w[0][6 + k];
    }
#endif
}

static inline void ad_dense(const float *x, int n, const float *w, const float *b, float *y, int m, int relu) {
    for (int j = 0; j < m; j++) {
        float v = b[j];
        for (int i = 0; i < n; i++) v += x[i] * w[i * m + j];
        y[j] = relu ? fmaxf(0.f, v) : v;
    }
}

static inline int ad_predict(const float w[WN][10], float *confidence) {
    float x[NN_IN], h1[NN_H1], h2[NN_H2], z[NN_OUT];
    ad_features(w, x);
    for (int i = 0; i < NN_IN; i++) x[i] = (x[i] - nn_mean[i]) / nn_scale[i];
    ad_dense(x, NN_IN, nn_w1, nn_b1, h1, NN_H1, 1);
    ad_dense(h1, NN_H1, nn_w2, nn_b2, h2, NN_H2, 1);
    ad_dense(h2, NN_H2, nn_w3, nn_b3, z, NN_OUT, 0);
    int best = 0;
    for (int i = 1; i < NN_OUT; i++) if (z[i] > z[best]) best = i;
    float sum = 0.f;
    for (int i = 0; i < NN_OUT; i++) sum += expf(z[i] - z[best]);
    *confidence = 1.f / sum;
    return best;
}
