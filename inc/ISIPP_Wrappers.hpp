//
// Created by User on 12/15/2026.
//

// ReSharper disable CppMemberFunctionMayBeStatic
#ifndef CBS_ISIPPWRAPPER_HPP
#define CBS_ISIPPWRAPPER_HPP
#include "ISIPP_BackTrackPathFinding.hpp"
#include "ISIPP_DelayReasoning.hpp"
#include "ISIPP_Problem.hpp"
#include "ISIPP_Tree.hpp"
#include "SpaceTimeAStar.h"

class SIPPProblemWrapper : public Problem
{
public:
    const ProblemInstance& instance;
    explicit SIPPProblemWrapper(const ProblemInstance& instance) : instance(instance) {}

    ~SIPPProblemWrapper() override = default;

    int getNumCol() const override { return instance.num_of_cols; }
    int getNumRow() const override { return instance.num_of_rows; }
    int getNumAgents() const override { return instance.num_of_agents; }

    void setObstacle(int flattened_coord, bool is_obstacle) override
    {
        throw std::runtime_error("unsupported for wrapped problem");
    }

    bool isObstacle(int flattened_coord) const override;

    std::list<int> getConnected(int cur_coord) const override;

    int getTransitionCost(int from, int to) const override;

    bool isValidTransition(int from, int to) const override;

    void setAgentStart(size_t agent_id, int flattened_coord) override
    {
        throw std::runtime_error("unsupported for wrapped problem");
    }

    int getAgentStart(size_t agent_id) const override;

    void setAgentGoal(size_t agent_id, int flattened_coord) override
    {
        throw std::runtime_error("unsupported for wrapped problem");
    }

    int getAgentGoal(size_t agent_id) const override;

    bool verifySolution(const std::vector<std::list<int>>& paths) const override
    {
        throw std::runtime_error("not yet implemented");
    }

    void printProblem() const override
    {
        throw std::runtime_error("not yet implemented");
    }
};

//TODO: positive constraint and length limits
using UnsafeConstraintData = std::pair<std::vector<UnsafeInterval>, std::vector<UnsafeTransition>>;

UnsafeConstraintData convertConflicts(
    const CBSNode& node,
    const ConstraintTable& initial_constraints,
    int agent
);

class SIPPWrapper : public SpaceTimeAStar
{
public:
    const SIPPProblemWrapper wrappedProblem;
    SIPPWrapper(const ProblemInstance& instance, int agent) :
            SpaceTimeAStar(instance, agent), wrappedProblem(instance) {}

    Path findPath(
        const CBSNode& node,
        const ConstraintTable& initial_constraints,
        const vector<Path*>& paths,
        int agent, int lower_bound) override;
    //
    string getName() const override;
};


#endif //CBS_ISIPPWRAPPER_HPP
