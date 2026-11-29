// =============================================================
// routing.h — PATHFINDER building map + multi-exit Dijkstra
// Same map and costs as Phase 0 and the online simulator.
// =============================================================
#pragma once
#include <Arduino.h>

//            Layout (costs in brackets)
//   ExitA -(1)- J1 -(2)- J2 -(4)- J4 -(1)- ExitB
//               |                 |
//               +-(4)-- J3 --(2)--+
enum { EXIT_A, J1, J2, J3, J4, EXIT_B, NUM_NODES };
const char* NODE_NAMES[NUM_NODES] = {"ExitA", "J1", "J2", "J3", "J4", "ExitB"};

struct Edge { uint8_t u, v; uint16_t cost; };
const Edge EDGES[] = {          // order matches the corridor bits in protocol.h
  {EXIT_A, J1,     1},          // E_EXIT_A
  {J1,     J2,     2},          // E_NW
  {J2,     J4,     4},          // E_NE
  {J1,     J3,     4},          // E_SW
  {J3,     J4,     2},          // E_SE
  {J4,     EXIT_B, 1},          // E_EXIT_B
};
const int NUM_EDGES = sizeof(EDGES) / sizeof(EDGES[0]);
const uint16_t INF = 0xFFFF;

// blockedMask: bit n = EDGES[n] blocked. fire: no route may pass THROUGH J2.
// Results: dist[] = cost to nearest reachable exit, nextHop[] = next node (-1 = no route)
void computeRoutes(uint8_t blockedMask, bool fire, uint16_t dist[], int nextHop[]) {
  bool done[NUM_NODES] = {false};
  for (int i = 0; i < NUM_NODES; i++) { dist[i] = INF; nextHop[i] = -1; }
  dist[EXIT_A] = 0;
  dist[EXIT_B] = 0;

  for (int k = 0; k < NUM_NODES; k++) {
    int u = -1;
    for (int i = 0; i < NUM_NODES; i++)
      if (!done[i] && dist[i] != INF && (u < 0 || dist[i] < dist[u])) u = i;
    if (u < 0) break;
    done[u] = true;
    if (fire && u == J2) continue;           // J2 can't be used as a through-route

    for (int e = 0; e < NUM_EDGES; e++) {
      if (blockedMask & (1 << e)) continue;
      int other;
      if (EDGES[e].u == u)      other = EDGES[e].v;
      else if (EDGES[e].v == u) other = EDGES[e].u;
      else continue;
      if (other == EXIT_A || other == EXIT_B) continue;
      uint32_t nd = (uint32_t)dist[u] + EDGES[e].cost;
      if (nd < dist[other]) { dist[other] = nd; nextHop[other] = u; }
    }
  }
}