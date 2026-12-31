#pragma once
#include <math.h>
#define nn_neuron_tanh tanhf
typedef struct {
  int in, out;
  const float *weights, *bias;
  float *act;
  float (*fn)(float);
} nn_layer_t;
typedef struct {
  const char *name;
  int n_in, n_out, n_layers;
  nn_layer_t *layers;
  const float *stddev_gaussian;
} nn_network_t;
static inline float nn_neuron_relu(float x) { return fmaxf(0, x); }
