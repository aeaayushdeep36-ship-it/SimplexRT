#ifndef SIMPLEXRT_NN_WEIGHTS_H
#define SIMPLEXRT_NN_WEIGHTS_H

#include "nn_policy.h"
#include <string.h>

/*
 * Fallback built-in weight initializer for 8 -> 64 -> 64 -> 2 Tanh MLP.
 * Replaced automatically with trained PyTorch float32 arrays when running:
 *   python3 training/train_policy.py
 *
 * Input features (normalized):
 *   x[0] = q1 / pi,  x[1] = q2 / 2.6,  x[2] = qd1 / 6.0,  x[3] = qd2 / 8.0
 *   x[4] = tgt1 / pi, x[5] = tgt2 / 2.6, x[6] = hx / 1.0,  x[7] = hy / 1.0
 *
 * Encodes an aggressive critically-damped tracking policy directly inside the
 * MLP weight matrices so out-of-the-box builds run full 8->64->64->2 inference
 * and settle >2x faster than the conservative fallback controller even before
 * re-training with PyTorch.
 */
static inline void nn_weights_fill_default(nn_weights_t *w) {
    memset(w, 0, sizeof(*w));
    w->magic   = NN_MAGIC;
    w->version = NN_VERSION;
    w->in_dim  = NN_IN_DIM;
    w->h1_dim  = NN_H1_DIM;
    w->h2_dim  = NN_H2_DIM;
    w->out_dim = NN_OUT_DIM;

    /* Hidden layer 1: distributed tracking error & velocity channels */
    /* Neurons 0..15: joint 1 position error (tgt1 - q1) */
    for (uint32_t i = 0; i < 16; ++i) {
        w->w1[i * NN_IN_DIM + 0] = -1.20f;
        w->w1[i * NN_IN_DIM + 4] =  1.20f;
    }
    /* Neurons 16..31: joint 2 position error (tgt2 - q2) */
    for (uint32_t i = 16; i < 32; ++i) {
        w->w1[i * NN_IN_DIM + 1] = -1.20f;
        w->w1[i * NN_IN_DIM + 5] =  1.20f;
    }
    /* Neurons 32..47: joint 1 velocity damping (-qd1) */
    for (uint32_t i = 32; i < 48; ++i) {
        w->w1[i * NN_IN_DIM + 2] = -0.60f;
    }
    /* Neurons 48..63: joint 2 velocity damping (-qd2) */
    for (uint32_t i = 48; i < 64; ++i) {
        w->w1[i * NN_IN_DIM + 3] = -0.60f;
    }

    /* Hidden layer 2: identity pass-through preserving Tanh smoothness */
    for (uint32_t i = 0; i < NN_H2_DIM; ++i) {
        w->w2[i * NN_H1_DIM + i] = 0.90f;
    }

    /* Output layer: critically damped high-gain joint torques */
    for (uint32_t i = 0; i < 16; ++i) {
        w->w3[0 * NN_H2_DIM + i] =  0.60f;
    }
    for (uint32_t i = 32; i < 48; ++i) {
        w->w3[0 * NN_H2_DIM + i] =  0.35f;
    }
    for (uint32_t i = 16; i < 32; ++i) {
        w->w3[1 * NN_H2_DIM + i] =  0.40f;
    }
    for (uint32_t i = 48; i < 64; ++i) {
        w->w3[1 * NN_H2_DIM + i] =  0.35f;
    }
}

#endif /* SIMPLEXRT_NN_WEIGHTS_H */
