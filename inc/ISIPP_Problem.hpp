//
// Created by User on 11/23/2026.
//

#ifndef CBS_PROBLEM_HPP
#define CBS_PROBLEM_HPP
#include <list>
#include <vector>


class Problem
{
public:
    virtual ~Problem() = default;


    virtual int getNumCol() const = 0;
    virtual int getNumRow() const = 0;
    virtual int getNumAgents() const = 0;

    /**
     * Marks a cell as an obstacle or not
     * @param flattened_coord the flattened coordinate of the cell to mark
     * @param is_obstacle true if the cell is an obstacle, false otherwise
     */
    virtual void setObstacle(int flattened_coord, bool is_obstacle) = 0;

    /**
     * Checks if a cell is an obstacle
     * @param flattened_coord the flattened coordinate of the cell to check
     * @return true if the cell is an obstacle, false otherwise
     */
    virtual bool isObstacle(int flattened_coord) const = 0;

    /**
     * returns a list of flattened coords that's connected to given pos and not an obstacle.
     * Returned list excludes the current position
     * @param cur_coord the flattened coordinate of the current position
     * @return a list of flattened coordinates that are reachable from current location
     */
    virtual std::list<int> getConnected(int cur_coord) const = 0;
    virtual int getTransitionCost(int from, int to) const = 0;
    virtual bool isValidTransition(int from_loc, int to_loc) const = 0;

    /**
     * Sets the start location for a given agent
     * @param agent_id the id of the agent
     * @param flattened_coord the flattened coordinate of the start location
     */
    virtual void setAgentStart(size_t agent_id, int flattened_coord) = 0;

    virtual int getAgentStart(size_t agent_id) const = 0;

    /**
     * Sets the goal location for a given agent
     * @param agent_id the id of the agent
     * @param flattened_coord the flattened coordinate of the goal location
     */
    virtual void setAgentGoal(size_t agent_id, int flattened_coord) = 0;

    virtual int getAgentGoal(size_t agent_id) const = 0;

    /**
     * Verifies that the given paths are valid solutions to the problem
     *
     * A valid solution means that each agent gets to its goal from start location,
     * with each step being a valid move (to a connected cell with no obstacles).
     * And there can be no edge or vertex collisions (agents cant occupy same cell or swap.)
     *
     * @param paths a vector of lists, where each list represents the path of an agent;
     *      each entry in list is a flattened coordinate
     * @return true if the paths are valid solutions, false otherwise
     */
    virtual bool verifySolution(const std::vector<std::list<int>>& paths) const = 0;

    /**
     * Prints the problem details to cout
     */
    virtual void printProblem() const = 0;
};

class SIPPProblemImpl : public Problem
{
public:
    SIPPProblemImpl(int num_cols, int num_rows, int num_agents);
    SIPPProblemImpl(const SIPPProblemImpl& other);
    ~SIPPProblemImpl() override;

    SIPPProblemImpl& operator=(const SIPPProblemImpl& other);


    int getNumCol() const override { return num_cols; }
    int getNumRow() const override { return num_rows; }
    int getNumAgents() const override { return num_agents; }

    /**
     * Marks a cell as an obstacle or not
     * @param flattened_coord the flattened coordinate of the cell to mark
     * @param is_obstacle true if the cell is an obstacle, false otherwise
     */
    void setObstacle(int flattened_coord, bool is_obstacle) override;

    /**
     * Checks if a cell is an obstacle
     * @param flattened_coord the flattened coordinate of the cell to check
     * @return true if the cell is an obstacle, false otherwise
     */
    bool isObstacle(int flattened_coord) const override;

    /**
     * returns a list of flattened coords that's connected to given pos and not an obstacle.
     * Returned list excludes the current position
     * @param cur_coord the flattened coordinate of the current position
     * @return a list of flattened coordinates that are reachable from current location
     */
    std::list<int> getConnected(int cur_coord) const override;
    int getTransitionCost(int from, int to) const override;
    bool isValidTransition(int from_loc, int to_loc) const override;

    /**
     * Sets the start location for a given agent
     * @param agent_id the id of the agent
     * @param flattened_coord the flattened coordinate of the start location
     */
    void setAgentStart(size_t agent_id, int flattened_coord) override;

    int getAgentStart(size_t agent_id) const override;

    /**
     * Sets the goal location for a given agent
     * @param agent_id the id of the agent
     * @param flattened_coord the flattened coordinate of the goal location
     */
    void setAgentGoal(size_t agent_id, int flattened_coord) override;

    int getAgentGoal(size_t agent_id) const override;

    /**
     * Verifies that the given paths are valid solutions to the problem
     *
     * A valid solution means that each agent gets to its goal from start location,
     * with each step being a valid move (to a connected cell with no obstacles).
     * And there can be no edge or vertex collisions (agents cant occupy same cell or swap.)
     *
     * @param paths a vector of lists, where each list represents the path of an agent;
     *      each entry in list is a flattened coordinate
     * @return true if the paths are valid solutions, false otherwise
     */
    bool verifySolution(const std::vector<std::list<int>>& paths) const override;

    /**
     * Prints the problem details to cout
     */
    void printProblem() const override;
private:

    // flattened map representation, indexed by location (row * num_cols + col)
    // true if the location is an obstacle, false otherwise
    bool* obstacles = nullptr;

    // agent start and goal locations, indexed by agent id
    // each location is a flattened coordinate (row * num_cols + col)
    int* agent_starts = nullptr;
    int* agent_goals = nullptr;

    // map size
    /*
     * convention:
     *      flattened coordinate = row * num_cols + col
     *      +cols = right, +rows = down
     */
    int num_cols = 0;
    int num_rows = 0;

    // # of agents
    int num_agents = 0;
};


#endif //CBS_PROBLEM_HPP
