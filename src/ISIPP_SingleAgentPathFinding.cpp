//
// Created by User on 12/09/2026.
//

#include "ISIPP_SingleAgentPathFinding.hpp"

bool isGoal(const SIPPData& sipp_data, const SIPPSearchNode& node, int goal_loc)
{
    // is goal if location = goal location, and arrival_t falls in the interval that extends to >= max_t
    if (node.state.loc != goal_loc)
    {
        return false;
    }
    auto& sipp_loc_entry = sipp_data.entries.at(node.state.loc);
    // find the interval that contains arrival_t
    const auto interval = sipp_loc_entry.findIntervalContaining(node.state.start_t);
    if (!interval.has_value())
    {
        return false;
    }
    // check if the interval extends to >= max_t
    return interval->end_t >= sipp_data.max_t;
}

std::list<int> extractPath(const SIPPSearchNode& node)
{
    std::list<int> path;
    const SIPPSearchNode* current = &node;
    while (true)
    {
        path.push_front(current->state.loc);
        if (current->t_until_this_node > 0)
        {
            // add the previous location t_until_this_node times
            for (int i = 0; i < current->t_until_this_node; ++i)
            {
                path.push_front(current->prev->state.loc);
            }
        }
        if (current->is_start)
        {
            break;
        }
        current = current->prev;
    }
    return path;
}

int heuristic(const SIPPData& sipp_data, int loc, int goal_loc)
{
    // use Manhattan distance as heuristic for now
    return manhattanDistance(loc, goal_loc, sipp_data.problem.getNumCol());
}

std::vector<SIPPSearchNode> getSuccessors(const SIPPData& sipp_data, const SIPPSearchNode& node, int goal_loc)
{
    std::vector<SIPPSearchNode> successors;
    // get the interval for this node
    auto& sipp_loc_entry = sipp_data.entries.at(node.state.loc);
    const auto interval = sipp_loc_entry.findIntervalContaining(node.state.start_t);
    if (!interval.has_value())
    {
        throw std::runtime_error("Current node's state is not in any interval");
    }
    // for each to-child transition, create a successor node
    for (const auto& transition_key : interval->sorted_keys_to_children)
    {
        const auto& transition = interval->all_to_children.at(transition_key);
        // create a successor node with the to_interval's start_t as the new state
        int prev_arrival = node.g_val;
        int departure_time = std::max(prev_arrival, transition.departure_start);
        if (departure_time >= transition.departure_end)
        {
            // not a valid successor, we arrived too late to take this transition
            continue;
        }
        int transition_cost = transition.arrival_start - transition.departure_start;
        int waiting_time = departure_time - prev_arrival;
        int arrival_time = departure_time + transition_cost;
        int new_h = heuristic(sipp_data, transition.to_interval.loc, goal_loc);
        SIPPSearchNode successor(transition.to_interval, waiting_time, &node, false, arrival_time, new_h);
        successors.push_back(successor);
    }
    return successors;
}

std::list<int> findSingleAgentPath(const SIPPData& sipp_data, int goal_loc)
{
    std::priority_queue<SIPPSearchNode, std::vector<SIPPSearchNode>, std::greater<>> open;
    std::unordered_set<SIPPIntervalKey, SIPPIntervalKey::Hash> closed;
    // start with the interval that contains the start location and time
    const auto& start_entry = sipp_data.entries.at(sipp_data.start_loc);
    const auto start_interval = start_entry.findIntervalContaining(0);
    if (!start_interval.has_value())
    {
        throw std::runtime_error("Start interval occupied at t=0, can not pathfind");
    }

    // start node
    SIPPSearchNode start_node(start_interval->getKey(), 0, nullptr, true, 0, heuristic(sipp_data, sipp_data.start_loc, goal_loc));
    open.push(start_node);

    // Appending to the deque keeps parent addresses valid through path reconstruction
    std::deque<SIPPSearchNode> expanded;

    // perform the search
    while (!open.empty())
    {
        const auto& current = expanded.emplace_back(open.top());
        open.pop();
        if (closed.contains(current.state))
        {
            continue;
        }

        closed.insert(current.state);

        // check if goal
        if (isGoal(sipp_data, current, goal_loc))
        {
            return extractPath(current);
        }

        // get successors
        auto successors = getSuccessors(sipp_data, current, goal_loc);
        for (auto& successor : successors)
        {
            if (closed.contains(successor.state))
            {
                continue;
            }

            // we do not close the node here, because we may reach the same interval
            // with a better path later on //TODO how bad is the performance impact of that
            open.push(successor);
        }
    }
    // if we reach here, no path found
    return {};
}
