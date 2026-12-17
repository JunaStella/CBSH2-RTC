//
// Created by User on 12/15/2026.
//

#include "ISIPP_Wrappers.hpp"

bool SIPPProblemWrapper::isObstacle(int flattened_coord) const
{
    return instance.isObstacle(flattened_coord);
}

std::list<int> SIPPProblemWrapper::getConnected(int cur_coord) const
{
    return instance.getNeighbors(cur_coord);
}

int SIPPProblemWrapper::getTransitionCost(int from, int to) const
{
    return 1;   //TODO verify this
}

bool SIPPProblemWrapper::isValidTransition(int from, int to) const
{
    return instance.validMove(from, to);
}

int SIPPProblemWrapper::getAgentStart(size_t agent_id) const
{
    return instance.start_locations.at(agent_id);
}

int SIPPProblemWrapper::getAgentGoal(size_t agent_id) const
{
    return instance.goal_locations.at(agent_id);
}

namespace
{

    class ConstraintTableAccessor final : public ConstraintTable
    {
    public:
        ConstraintTableAccessor(const ConstraintTable& table) : ConstraintTable(table) {}
        using ConstraintTable::build;
        using ConstraintTable::length_min;
        using ConstraintTable::length_max;
        using ConstraintTable::getNumOfLandmarks;
        using ConstraintTable::getNumOfPositiveConstraintSets;
        const auto& ranges() const { return ct; }
    };

    void guardUnsupportedConstraints(const CBSNode& node, const ConstraintTable& initial)
    {
        //TODO currently only negative constraints are supported
        //  not supported: minimum/maximum path length, landmarks, positive constraints

        // invalid constraint types
        if (initial.length_min != 0 || initial.length_max != MAX_TIMESTEP ||
            initial.getNumOfLandmarks() != 0 ||
            initial.getNumOfPositiveConstraintSets() != 0)
            throw std::invalid_argument("Unsupported initial constraints");

        // check all constraints in the CBS tree from current node upwards to the root
        for (auto p = &node; p->parent != nullptr; p = p->parent)
        {
            if (p->constraints.empty())
                throw std::invalid_argument("Empty non-root constraint group");

            const auto& first = p->constraints.front();
            const auto type = std::get<4>(first);
            if (type != VERTEX && type != EDGE && type != RANGE && type != BARRIER)
                throw std::invalid_argument("Expected a negative CBS constraint");

            if ((type == EDGE || type == RANGE) && p->constraints.size() != 1)
                throw std::invalid_argument("Expected a single EDGE or RANGE");

            for (const auto& c : p->constraints)
                if (std::get<0>(c) != std::get<0>(first) || std::get<4>(c) != type)
                    throw std::invalid_argument("Mixed CBS constraint group");
        }
    }
}

UnsafeConstraintData convertConflicts(const CBSNode& node, const ConstraintTable& initial_constraints, int agent)
{
    guardUnsupportedConstraints(node, initial_constraints);

    ConstraintTableAccessor table(initial_constraints);

    const auto n = table.map_size;
    if (n == 0 || n > INT_MAX || table.num_col == 0)
        throw std::invalid_argument("Invalid grid dimensions");

    // this builds all the constraints from CBS up to this node into the constraint table
    table.build(node, agent);

    UnsafeConstraintData result;
    auto& [vertices, edges] = result;

    for (const auto& [location_or_edge, ranges] : table.ranges())
    {
        if (location_or_edge < n)   // is location
        {
            for (auto [lo, hi] : ranges)
            {
                lo = std::max(lo, 0);
                if (lo < hi)
                    vertices.emplace_back(static_cast<int>(location_or_edge), lo, hi);
            }
            continue;
        }

        // edge constraint: key = (1 + from) * n + to (ConstraintTable::getEdgeIndex)
        const auto from = location_or_edge / n - 1;
        const auto to = location_or_edge % n;
        if (from >= n)
        {
            throw std::invalid_argument("Invalid edge constraint");
        }
        if (from == to)
        {
            throw std::runtime_error("wait constraint is not yet supported");
        }

        for (const auto& [lo, hi] : ranges)
        {
            if (hi >= MAX_TIMESTEP)
                throw std::invalid_argument("Permanent edge needs a finite horizon");

            int departure_start = lo - 1;
            int departure_end = hi - 1;
            if (departure_start < 0)
                departure_start = 0;

            edges.emplace_back(static_cast<int>(from), static_cast<int>(to), departure_start, departure_end);
        }
    }

    auto deduplicate = [](auto& v) {
        std::sort(v.begin(), v.end());
        v.erase(std::unique(v.begin(), v.end()), v.end());
    };
    deduplicate(vertices);
    deduplicate(edges);
    return result;
}

Path SIPPWrapper::findPath(const CBSNode& node, const ConstraintTable& initial_constraints, const vector<Path*>& paths,
    int agent, int lower_bound)
{
    SIPPData initialData(
        this->wrappedProblem,
        MAX_TIMESTEP,
        start_location,
        goal_location
    );

    auto [vertices, edges] = convertConflicts(node, initial_constraints, agent);

    for (const auto& ban : vertices)
        if (ban.loc == start_location && ban.start_t == 0)
            return Path{};  // this agent cannot occupy its required start

    IncrementalIntervalModification edit(initialData);
    const auto report = edit.performDelayReasoning(vertices, std::move(edges));
    SIPPData updated(edit);
    const auto path_loc = backtrackForSingleAgentPath(updated, goal_location);

    Path path{};
    for (const auto& cell : path_loc)
    {
        path.emplace_back(cell);
    }

    return path;
}

string SIPPWrapper::getName() const
{
    return "iSIPP";
}
