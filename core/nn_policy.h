#ifndef SIMPLEXRT_NN_POLICY_H
#define SIMPLEXRT_NN_POLICY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define NN_MAGIC    0x53525457u /* "SRTW" */
#define NN_VERSION  1u

#define NN_IN_DIM   8u
#define NN_H1_DIM   64u
#define NN_H2_DIM   64u
#define NN_OUT_DIM  2u

/* Flat binary weight layout (compatible with SHMCTL_SEAL mmap & train_policy.py) */
typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t in_dim;
    uint32_t h1_dim;
    uint32_t h2_dim;
    uint32_t out_dim;
    float    w1[NN_H1_DIM * NN_IN_DIM];
    float    b1[NN_H1_DIM];
    float    w2[NN_H2_DIM * NN_H1_DIM];
    float    b2[NN_H2_DIM];
    float    w3[NN_OUT_DIM * NN_H2_DIM];
    float    b3[NN_OUT_DIM];
} nn_weights_t;

typedef struct {
    const nn_weights_t *weights;
    nn_weights_t        owned;
} nn_policy_t;

/* Initialize policy using built-in default weights (zero external files needed) */
void nn_policy_init_default(nn_policy_t *pol);

/* Bind policy directly to a validated memory-mapped buffer (e.g., SHMCTL_SEAL) */
bool nn_policy_bind_buffer(nn_policy_t *pol, const void *buf, size_t len);

/* Run deterministic zero-malloc 8 -> 64 -> 64 -> 2 Tanh MLP forward pass */
void nn_policy_infer(const nn_policy_t *pol,
                     const double q[2], const double qd[2],
                     const double target_q[2], const double human_pos[2],
                     double tau_out[2]);

#ifdef __cplusplus
}
#endif

#endif /* SIMPLEXRT_NN_POLICY_H */
