#pragma once
enum { WAYPOINT_START, WAYPOINT_GATE };
typedef struct {
  float x, y, z, psi, gate_psi, v_sp;
  int type;
} waypoint_t;
typedef struct {
  int num;
  waypoint_t *waypoints, *next_waypoint;
  int next_waypoint_idx, num_gates_passed, num_gates_recovery;
} flightplan_t;
static flightplan_t *flightplan;
