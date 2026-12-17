//
// Created by User on 12/14/2026.
//

#include "ISIPP_BackTrackPathFinding.hpp"

#include <cassert>

#include "ISIPP_Tree.hpp"

static bool isStartInterval(const SIPPData& sipp_data, const SIPPIntervalKey& interval_key)
{
    return interval_key.loc == sipp_data.start_loc && interval_key.start_t == 0;
}

std::list<int> backtrackForSingleAgentPath(const SIPPData& sipp_data, const int goal_loc)
{
    // find goal interval (interval at goal_loc containing max_t - 1)
    // if no such interval exists, return empty path
    if (!sipp_data.entries.contains(goal_loc))
    {
        return {};
    }
    auto& goal_entry = sipp_data.entries.at(goal_loc);
    auto goal_interval_opt = goal_entry.findIntervalContaining(sipp_data.max_t - 1);
    if (!goal_interval_opt.has_value())
    {
        return {};
    }

    SIPPIntervalKey current_key = goal_interval_opt->getKey();
    std::list<int> path;
    // perform backtracking until reaching start location
    while (true)
    {
        path.push_front(current_key.loc);
        // reached start
        if (isStartInterval(sipp_data, current_key))
        {
            return path;
        }
        // find first transition to current interval
        auto cur_interval = sipp_data.entries.at(current_key.loc).getIntervalByKey(current_key);
        auto first_transition_opt = cur_interval.getTransitionForEarliestArrival();
        if (!first_transition_opt.has_value())
        {
            // this should not happen for a proper SIPPData
            // because if an interval has no support it should have been removed
            throw std::runtime_error("No transition found to reach interval during backtracking");
        }
        auto prev_interval_key = first_transition_opt->from_interval;
        const auto departure_time_from_prev = first_transition_opt->departure_start;

        assert(departure_time_from_prev >= prev_interval_key.start_t);

        // if we did not depart from the start interval, we need to add wait_t copies of the previous location
        const int wait_t = departure_time_from_prev - prev_interval_key.start_t;
        for (int i = 0; i < wait_t; ++i)
        {
            path.push_front(prev_interval_key.loc);
        }
        current_key = prev_interval_key;
    }
}
