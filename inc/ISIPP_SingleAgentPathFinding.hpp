//
// Created by User on 12/09/2026.
//

#ifndef SIPP_CBS_SIPPSINGLEAGENTPATHFINDING_HPP
#define SIPP_CBS_SIPPSINGLEAGENTPATHFINDING_HPP
#include <deque>
#include <list>
#include <queue>

#include "ISIPP_Helpers.hpp"
#include "ISIPP_Problem.hpp"
#include "ISIPP_Tree.hpp"

class SIPPData;


// at actual expansion, we can use the normal SIPP
class SIPPSearchNode
{
public:
    SIPPIntervalKey state;

    // how long should we stay at the previous node before moving to this node
    // (used in path extraction to add wait_t number of copies of the previous location)
    int t_until_this_node;
    const SIPPSearchNode* prev;
    bool is_start;
    int g_val, h_val;// cost from start to this node, and heuristic cost from this node to goal
    int f_val() const { return g_val + h_val; }
    SIPPSearchNode(SIPPIntervalKey state, int t_until_this_node, const SIPPSearchNode* prev, bool is_start, int g_val, int h_val):
        state(state), t_until_this_node(t_until_this_node), prev(prev), is_start(is_start), g_val(g_val), h_val(h_val) {}

    SIPPSearchNode(const SIPPSearchNode& other) = default;

    SIPPSearchNode& operator=(const SIPPSearchNode& other)
    {
        if (this == &other)
        {
            return *this;
        }
        this->state = other.state;
        this->t_until_this_node = other.t_until_this_node;
        this->prev = other.prev;
        this->is_start = other.is_start;
        this->g_val = other.g_val;
        this->h_val = other.h_val;
        return *this;
    }

    bool operator==(const SIPPSearchNode& other) const
    {
        return state == other.state && t_until_this_node == other.t_until_this_node && g_val == other.g_val && h_val == other.h_val;
    }
    bool operator!=(const SIPPSearchNode& other) const
    {
        return !(*this == other);
    }
    bool operator<(const SIPPSearchNode& other) const
    {
        // sort by f_val first, then h_val, then g_val, then wait_t, then state
        return f_val() < other.f_val() || (f_val() == other.f_val() && h_val < other.h_val) ||
            (f_val() == other.f_val() && h_val == other.h_val && g_val < other.g_val) ||
            (f_val() == other.f_val() && h_val == other.h_val && g_val == other.g_val && t_until_this_node < other.t_until_this_node) ||
            (f_val() == other.f_val() && h_val == other.h_val && g_val == other.g_val && t_until_this_node == other.t_until_this_node && state < other.state);
    }
    bool operator>(const SIPPSearchNode& other) const
    {
        return other < *this;
    }
    bool operator<=(const SIPPSearchNode& other) const
    {
        return (*this < other) || (*this == other);
    }
    bool operator>=(const SIPPSearchNode& other) const
    {
        return (*this > other) || (*this == other);
    }
};


bool isGoal(const SIPPData& sipp_data, const SIPPSearchNode& node, int goal_loc);

std::list<int> extractPath(const SIPPSearchNode& node);

int heuristic(const SIPPData& sipp_data, int loc, int goal_loc);

std::vector<SIPPSearchNode> getSuccessors(const SIPPData& sipp_data, const SIPPSearchNode& node, int goal_loc);

std::list<int> findSingleAgentPath(const SIPPData& sipp_data, int goal_loc);

#endif //SIPP_CBS_SIPPSINGLEAGENTPATHFINDING_HPP
