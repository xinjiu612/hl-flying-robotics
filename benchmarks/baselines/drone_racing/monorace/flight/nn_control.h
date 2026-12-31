#pragma once
#define nn_default_run_func NULL
typedef struct {
  nn_network_t *network;
  int gates_ahead;
  void *run_func;
} nn_controller_t;
static nn_controller_t *neural_controller;
