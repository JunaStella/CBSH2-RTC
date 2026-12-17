//
// Created by User on 12/14/2026.
//

#ifndef SIPP_CBS_SIPPBACKTRACKPATHFINDING_HPP
#define SIPP_CBS_SIPPBACKTRACKPATHFINDING_HPP
#include <list>

/* alternative pathfinding that uses the transition data to find a path,
 * by starting from the goal and following the first transition (at start_t) back to start
 *
 * This produces a valid and optimal path because arriving at an interval at start_t (earliest possible time)
 *  means the agent must have taken the earliest transition to that interval, and thus the path is optimal.
 *
 * TODO: option to minimize internal conflict by choosing another transition if there are multiple
 *  and some leads to conflict with other agents at this node
 */

class SIPPData;

std::list<int> backtrackForSingleAgentPath(const SIPPData& sipp_data, int goal_loc);

#endif //SIPP_CBS_SIPPBACKTRACKPATHFINDING_HPP
