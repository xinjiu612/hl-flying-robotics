// Compile one translation unit per unmodified upstream firmware export.
// The export has weights and descriptors but no firmware runtime.
#include EXPORT_FILE
void INFERENCE(const float *x, float *action) {
  for (int k = 0; k < network.n_layers; k++) {
    nn_layer_t l = network.layers[k];
    for (int i = 0; i < l.out; i++) {
      float z = l.bias[i];
      for (int j = 0; j < l.in; j++)
        z += x[j] * l.weights[i * l.in + j];
      l.act[i] = l.fn ? l.fn(z) : z;
    }
    x = l.act;
  }
  for (int i = 0; i < 4; i++)
    action[i] = fminf(1, fmaxf(-1, x[i]));
}
