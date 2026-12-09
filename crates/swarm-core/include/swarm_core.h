#ifndef SWARM_CORE_H
#define SWARM_CORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct { double x, y, z; } FfiVec3;
typedef struct { uint32_t agent_id, task_id; double score; } FfiBid;
typedef struct { uint32_t agent_id, task_id; } FfiTaskAssignment;
typedef struct {
    FfiVec3 pos, vel, pref_vel;
    double radius, max_speed;
} FfiAgentState;
typedef struct {
    size_t step_index, assignments, dropped_packets;
} FfiSimMetrics;
typedef struct SwarmSimHandle SwarmSimHandle;

size_t swarm_assign_tasks(
    const FfiBid *bids_ptr, size_t bids_len,
    FfiTaskAssignment *out_ptr, size_t out_cap);
FfiVec3 swarm_orca_step(
    const FfiAgentState *agent,
    const FfiAgentState *neighbors_ptr, size_t neighbors_len,
    double horizon);
SwarmSimHandle *swarm_sim_new(double dt, double orca_horizon);
void swarm_sim_free(SwarmSimHandle *handle);
bool swarm_sim_add_agent(
    SwarmSimHandle *handle, uint32_t id, const FfiAgentState *state);
bool swarm_sim_add_task(SwarmSimHandle *handle, uint32_t id, FfiVec3 pos);
size_t swarm_sim_agent_positions(
    const SwarmSimHandle *handle, FfiVec3 *out_ptr, size_t out_cap);
FfiSimMetrics swarm_sim_step(SwarmSimHandle *handle);

#ifdef __cplusplus
}
#endif

#endif /* SWARM_CORE_H */
