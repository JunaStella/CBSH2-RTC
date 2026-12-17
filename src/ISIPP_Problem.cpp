//
// Created by User on 11/23/2026.
//

#include "ISIPP_Problem.hpp"

#include <algorithm>
#include <unordered_set>
#include <iostream>

#include "ISIPP_Helpers.hpp"


SIPPProblemImpl::SIPPProblemImpl(const int num_cols, const int num_rows, const int num_agents)
{
    this->num_cols = num_cols;
    this->num_rows = num_rows;
    this->num_agents = num_agents;
    obstacles = new bool[num_cols * num_rows]();
    agent_starts = new int[num_agents]();
    agent_goals = new int[num_agents]();
}

SIPPProblemImpl::SIPPProblemImpl(const SIPPProblemImpl& other)
{
    this->num_cols = other.num_cols;
    this->num_rows = other.num_rows;
    this->num_agents = other.num_agents;
    obstacles = new bool[num_cols * num_rows]();
    agent_starts = new int[num_agents]();
    agent_goals = new int[num_agents]();

    std::copy_n(other.obstacles, num_cols * num_rows, obstacles);
    std::copy_n(other.agent_starts, num_agents, agent_starts);
    std::copy_n(other.agent_goals, num_agents, agent_goals);
}

SIPPProblemImpl::~SIPPProblemImpl()
{
    delete[] obstacles;
    delete[] agent_starts;
    delete[] agent_goals;
}

SIPPProblemImpl& SIPPProblemImpl::operator=(const SIPPProblemImpl& other)
{
    if (this == &other)
    {
        return *this;
    }

    this->num_cols = other.num_cols;
    this->num_rows = other.num_rows;
    this->num_agents = other.num_agents;

    delete[] obstacles;
    delete[] agent_starts;
    delete[] agent_goals;

    obstacles = new bool[num_cols * num_rows]();
    agent_starts = new int[num_agents]();
    agent_goals = new int[num_agents]();

    std::copy_n(other.obstacles, num_cols * num_rows, obstacles);
    std::copy_n(other.agent_starts, num_agents, agent_starts);
    std::copy_n(other.agent_goals, num_agents, agent_goals);

    return *this;
}

// ReSharper disable once CppMemberFunctionMayBeConst
void SIPPProblemImpl::setObstacle(const int flattened_coord, const bool is_obstacle)
{
    obstacles[flattened_coord] = is_obstacle;
}

bool SIPPProblemImpl::isObstacle(const int flattened_coord) const
{
    return obstacles[flattened_coord];
}

std::list<int> SIPPProblemImpl::getConnected(const int cur_coord) const
{
    std::list<int> connected;
    const int row = cur_coord / num_cols;
    const int col = cur_coord % num_cols;

    // Check all four directions (up, down, left, right)
    if (row > 0 && !isObstacle(flattenCoord(row - 1, col, num_cols))) // Up
        connected.push_back(flattenCoord(row - 1, col, num_cols));
    if (row < num_rows - 1 && !isObstacle(flattenCoord(row + 1, col, num_cols))) // Down
        connected.push_back(flattenCoord(row + 1, col, num_cols));
    if (col > 0 && !isObstacle(flattenCoord(row, col - 1, num_cols))) // Left
        connected.push_back(flattenCoord(row, col - 1, num_cols));
    if (col < num_cols - 1 && !isObstacle(flattenCoord(row, col + 1, num_cols))) // Right
        connected.push_back(flattenCoord(row, col + 1, num_cols));

    return connected;
}

// ReSharper disable once CppMemberFunctionMayBeStatic
int SIPPProblemImpl::getTransitionCost(const int from, const int to) const
{
    // assume 4-connected now so everything is unit cost //TODO consider diagonal moves etc
    return 1;
}

bool SIPPProblemImpl::isValidTransition(int from_loc, int to_loc) const
{
    // is a valid transition only if the two locations are connected (or are the same location) and both locations are not obstacles
    if (from_loc == to_loc)
    {
        return !isObstacle(from_loc);
    }
    auto connected = getConnected(from_loc);
    return std::ranges::find(connected, to_loc) != connected.end() && !isObstacle(to_loc);
}

// ReSharper disable once CppMemberFunctionMayBeConst
void SIPPProblemImpl::setAgentStart(const size_t agent_id, const int flattened_coord)
{
    agent_starts[agent_id] = flattened_coord;
}

int SIPPProblemImpl::getAgentStart(const size_t agent_id) const
{
    return agent_starts[agent_id];
}

// ReSharper disable once CppMemberFunctionMayBeConst
void SIPPProblemImpl::setAgentGoal(const size_t agent_id, const int flattened_coord)
{
    agent_goals[agent_id] = flattened_coord;
}

int SIPPProblemImpl::getAgentGoal(const size_t agent_id) const
{
    return agent_goals[agent_id];
}

struct EdgeTransition
{
    int from;
    int to;

    struct Hash
    {
        std::size_t operator()(const EdgeTransition& et) const
        {
            return std::hash<int>()(et.from) ^ (std::hash<int>()(et.to) << 1);
        }
    };
    bool operator==(const EdgeTransition& other) const
    {
        return from == other.from && to == other.to;
    }
};

bool SIPPProblemImpl::verifySolution(const std::vector<std::list<int>>& paths) const
{
    // if we're missing any paths for any agent, then the solution is invalid
    if (paths.size() != num_agents)
        return false;
    for (int agent_id = 0; agent_id < num_agents; ++agent_id)
    {
        const auto& path = paths[agent_id];
        // if any path is empty, then the solution is invalid
        if (path.empty())
        {
            return false;
        }
        // if a path does not start at the agent's start location or end at the agent's goal location, then the solution is invalid
        if (path.front() != agent_starts[agent_id] || path.back() != agent_goals[agent_id])
        {
            return false;
        }
    }

    // Check for collisions and out-of-bounds moves
    for (int t = 0; ; ++t)
    {
        std::unordered_set<int> occupied_positions;
        std::unordered_set<EdgeTransition, EdgeTransition::Hash> occupied_transitions;
        bool all_agents_done = true;

        for (int agent_id = 0; agent_id < num_agents; ++agent_id)
        {
            const auto& path = paths[agent_id];

            // clamp index to the last position if the path is shorter than t
            // (agents stay at their goal after reaching it)
            auto pos = (t < path.size()) ? std::next(path.begin(), t) : std::prev(path.end());
            int flattened_coord = *pos;

            // Check if the position is valid
            if (flattened_coord < 0 || flattened_coord >= num_cols * num_rows || isObstacle(flattened_coord))
                return false;

            // Check for collisions
            if (!occupied_positions.insert(flattened_coord).second)
                return false;

            if (t > 0)
            {
                // Check for edge collisions (swapping positions)
                auto prev_pos = (t - 1 < path.size()) ? std::next(path.begin(), t - 1) : std::prev(path.end());
                const int prev_flattened_coord = *prev_pos;
                if (EdgeTransition transition{.from = prev_flattened_coord, .to = flattened_coord};
                    !occupied_transitions.insert(transition).second)
                {
                    return false;
                }
            }

            if (t < path.size())
                all_agents_done = false;
        }

        if (all_agents_done)
            break;
    }

    return true;
}

void SIPPProblemImpl::printProblem() const
{
    // width & height
    std::cout << num_cols << " cols, " << num_rows << " rows" << std::endl;

    // map content
    for (int row = 0; row < num_rows; ++row)
    {
        for (int col = 0; col < num_cols; ++col)
        {
            if
            (
                const int flattened_coord = flattenCoord(row, col, num_cols);
                isObstacle(flattened_coord)
            )
                std::cout << '#';
            else
                std::cout << '.';
        }
        std::cout << std::endl;
    }

    // all agent starts and goals
    for (int agent_id = 0; agent_id < num_agents; ++agent_id)
    {
        const int start_col = agent_starts[agent_id] % num_cols;
        const int start_row = agent_starts[agent_id] / num_cols;
        const int goal_col = agent_goals[agent_id] % num_cols;
        const int goal_row = agent_goals[agent_id] / num_cols;

        std::cout << agent_id << ": Start(" << start_row << ", " << start_col << "), Goal(" << goal_row << ", " << goal_col << ")" << std::endl;
    }
}