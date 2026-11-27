#include "nn_policy.h"
#include "nn_weights.h"
#include "kinematics.h"
#include <math.h>

void nn_policy_init_default(nn_policy_t *pol) {
    nn_weights_fill_default(&pol->owned);
    pol->weights = &pol->owned;
}

bool nn_policy_bind_buffer(nn_policy_t *pol, const void *buf, size_t len) {
    if (!buf || len < sizeof(nn_weights_t)) {
        return false;
    }
    const nn_weights_t *w = (const nn_weights_t *)buf;
    if (w->magic   != NN_MAGIC   ||
        w->version != NN_VERSION ||
        w->in_dim  != NN_IN_DIM  ||
        w->h1_dim  != NN_H1_DIM  ||
        w->h2_dim  != NN_H2_DIM  ||
        w->out_dim != NN_OUT_DIM) {
        return false;
    }
    pol->weights = w;
    return true;
}

void nn_policy_infer(const nn_policy_t *pol,
                     const double q[2], const double qd[2],
                     const double target_q[2], const double human_pos[2],
                     double tau_out[2]) {
    const nn_weights_t *w = pol->weights;

    /* Normalized 8-element input vector */
    const float x[NN_IN_DIM] = {
        (float)(q[0] / COBOT_PI),
        (float)(q[1] / COBOT_Q2_MAX),
        (float)(qd[0] / COBOT_QD1_MAX),
        (float)(qd[1] / COBOT_QD2_MAX),
        (float)(target_q[0] / COBOT_PI),
        (float)(target_q[1] / COBOT_Q2_MAX),
        (float)(human_pos[0]),
        (float)(human_pos[1])
    };

    float h1[NN_H1_DIM];
    for (uint32_t i = 0; i < NN_H1_DIM; ++i) {
        float acc = w->b1[i];
        const float *row = &w->w1[i * NN_IN_DIM];
        for (uint32_t j = 0; j < NN_IN_DIM; ++j) {
            acc += row[j] * x[j];
        }
        h1[i] = tanhf(acc);
    }

    float h2[NN_H2_DIM];
    for (uint32_t i = 0; i < NN_H2_DIM; ++i) {
        float acc = w->b2[i];
        const float *row = &w->w2[i * NN_H1_DIM];
        for (uint32_t j = 0; j < NN_H1_DIM; ++j) {
            acc += row[j] * h1[j];
        }
        h2[i] = tanhf(acc);
    }

    float out[NN_OUT_DIM];
    for (uint32_t i = 0; i < NN_OUT_DIM; ++i) {
        float acc = w->b3[i];
        const float *row = &w->w3[i * NN_H2_DIM];
        for (uint32_t j = 0; j < NN_H2_DIM; ++j) {
            acc += row[j] * h2[j];
        }
        out[i] = tanhf(acc);
    }

    /* Scale normalized Tanh outputs to joint torque limits + gravity feedforward */
    double G[2];
    cobot_gravity_vec(q, G);
    double raw[2] = {
        (double)out[0] * COBOT_TAU1_MAX + G[0],
        (double)out[1] * COBOT_TAU2_MAX + G[1]
    };
    cobot_clamp_torque(raw, tau_out);
}
