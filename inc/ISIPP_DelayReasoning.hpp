//
// Created by User on 12/08/2026.
//

#ifndef SIPP_CBS_SIPPDELAYREASONING_HPP
#define SIPP_CBS_SIPPDELAYREASONING_HPP
#include <algorithm>
#include <unordered_map>

#include "ISIPP_Tree.hpp"


struct IntervalModificationResult
{
    SIPPIntervalKey modified_interval;
    std::vector<SIPPIntervalKey> possibly_affected_children;
};

struct IntervalSplitResult
{
    SIPPIntervalKey first_half;
    SIPPIntervalKey second_half;
    std::vector<SIPPIntervalKey> possibly_affected_children;
};

struct DelayUpdateResult
{
    std::vector<std::pair<SIPPIntervalKey, SIPPIntervalKey>> delayed;
    std::vector<SIPPIntervalKey> invalidated;
    std::vector<SIPPIntervalKey> possibly_affected_children;
};

struct SIPPIntervalDelay
{
    SIPPIntervalKey orig;
    int delay;
    SIPPIntervalKey after_delay;
};

// returned as the result of delay reasoning
struct PartialDelayReasoningResult
{
    std::unordered_map<SIPPIntervalKey, SIPPIntervalDelay, SIPPIntervalKey::Hash> delayed;
    std::unordered_set<SIPPIntervalKey, SIPPIntervalKey::Hash> invalidated;
    std::unordered_map<SIPPIntervalKey, std::pair<SIPPIntervalKey, SIPPIntervalKey>, SIPPIntervalKey::Hash> split;
};

struct DelayReasoningResult
{
    // for now it is not guaranteed that these three will contain valid keys,
    // TODO but if it proves useful maybe we can add them (requires a proper merging logic)
    std::unordered_map<SIPPIntervalKey, SIPPIntervalDelay, SIPPIntervalKey::Hash> delayed;
    std::unordered_set<SIPPIntervalKey, SIPPIntervalKey::Hash> invalidated;
    std::unordered_map<SIPPIntervalKey, std::pair<SIPPIntervalKey, SIPPIntervalKey>, SIPPIntervalKey::Hash> split;


    std::optional<SIPPIntervalKey> final_goal_interval; // nullopt if goal is unreachable or infeasible
    int delay_at_goal;
};

// records all conflicting unsafe intervals for a given interval
// for initializing the conflict reasoning (identifying initial conflicts)
struct IntervalConflictData
{
    SIPPIntervalKey interval;
    std::vector<UnsafeInterval> unsafe_intervals;
};

// for child interval propagation
struct DelayedChildIntervalData
{
    const SIPPIntervalKey interval;
    int delay_amount;
};
struct ChildIntervalUpdateResult
{
    std::vector<DelayedChildIntervalData> affected_children;
    std::vector<SIPPIntervalKey> invalidated_children;
};

class IncrementalIntervalModification
{
public:
    const SIPPData& original_data;
    // store copy of interval that is modified (e.g. transitions changed)
    std::unordered_map<SIPPIntervalKey, SIPPInterval, SIPPIntervalKey::Hash> modified;
    // store any new intervals (result of splitting an existing interval)
    std::unordered_map<SIPPIntervalKey, SIPPInterval, SIPPIntervalKey::Hash> new_intervals;
    // any removed intervals (if an interval is completely covered by unsafe intervals
    // or have no more incoming transitions)
    std::unordered_set<SIPPIntervalKey, SIPPIntervalKey::Hash> removed_intervals;

    // all intervals at original_data.goal_loc, for finding the last interval & reporting delay at goal
    std::vector<SIPPIntervalKey> intervals_at_goal;

    explicit IncrementalIntervalModification (const SIPPData& original_data) : original_data(original_data)
    {
        this->delayReasoningPerformed = false;
        this->delayReasoningCompleted = false;
        this->modified = std::unordered_map<SIPPIntervalKey, SIPPInterval, SIPPIntervalKey::Hash>();
        this->new_intervals = std::unordered_map<SIPPIntervalKey, SIPPInterval, SIPPIntervalKey::Hash>();
        this->removed_intervals = std::unordered_set<SIPPIntervalKey, SIPPIntervalKey::Hash>();
        this->intervals_at_goal = std::vector<SIPPIntervalKey>();

        // copy all intervals at goal_loc into intervals_at_goal
        if (original_data.entries.contains(original_data.goal_loc))
        {
            // preserve order so that we can find the last interval at goal_loc
            auto& goal_entry = original_data.entries.at(original_data.goal_loc);
            for (const auto& key : goal_entry.interval_keys)
            {
                intervals_at_goal.push_back(key);
            }
        }
    }

private:
    friend SIPPData;

    void insertGoalInterval(const SIPPInterval& interval)
    {
        // bisect-insert into intervals_at_goal
        const auto& it =
            std::ranges::lower_bound(intervals_at_goal, interval.getKey());
        intervals_at_goal.insert(it, interval.getKey());
    }

    void removeFromGoalIntervalIfIsGoal(const SIPPIntervalKey& key)
    {
        // only attempt to remove if the interval is at goal_loc
        if (key.loc != original_data.goal_loc)
        {
            return;
        }

        const auto& it = std::ranges::find(intervals_at_goal, key);
        if (it == intervals_at_goal.end())
        {
            throw std::runtime_error("Goal interval not found in intervals_at_goal");
        }
        intervals_at_goal.erase(it);
    }

    SIPPInterval getInterval(const SIPPIntervalKey& key) const
    {
        // get an interval, in order of new -> modified -> original
        // if not found or in removed_intervals, throw an exception
        if (removed_intervals.contains(key))
        {
            throw std::runtime_error("Interval has been removed");
        }
        if (new_intervals.contains(key))
        {
            return new_intervals.at(key);
        }
        if (modified.contains(key))
        {
            return modified.at(key);
        }
        if (original_data.entries.contains(key.loc))
        {
            const auto& entry = original_data.entries.at(key.loc);
            if (entry.intervals.contains(key))
            {
                return entry.intervals.at(key);
            }
        }
        throw std::runtime_error("Interval not found in any source");
    }

    void addInterval(SIPPInterval& interval)
    {
        // add a new interval into the new_intervals map
        // if the interval's key is in removed, it is removed from removed_intervals
        auto key = interval.getKey();
        if (removed_intervals.contains(key))
        {
            removed_intervals.erase(key);
        }
        // remove from modified/new if it already exists, and add to new_intervals
        modified.erase(key);
        new_intervals.erase(key);
        new_intervals.insert({key, interval});
        // if the interval is at goal_loc, add to intervals_at_goal
        if (interval.loc == original_data.goal_loc)
        {
            insertGoalInterval(interval);
        }
    }

    SIPPInterval& getIntervalRef(const SIPPIntervalKey& key)
    {
        // get a reference to an interval for modification
        // if interval in new or modified, return reference to that
        // if interval in original, copy to modified and return reference to that
        // if interval in removed_intervals or not found, throw an exception

        if (removed_intervals.contains(key))
        {
            throw std::runtime_error("Interval has been removed");
        }
        if (new_intervals.contains(key))
        {
            return new_intervals.at(key);
        }
        if (modified.contains(key))
        {
            return modified.at(key);
        }
        if (original_data.entries.contains(key.loc))
        {
            const auto& entry = original_data.entries.at(key.loc);
            if (entry.intervals.contains(key))
            {
                // copy to modified and return reference
                modified.insert({key, entry.intervals.at(key)});
                return modified.at(key);
            }
        }
        throw std::runtime_error("Interval not found in any source");
    }

    void removeInterval(const SIPPIntervalKey& key)
    {
        // remove an interval from the data structure
        // if the interval is in new_intervals, remove it from there
        // if the interval is in modified, remove it from there and add to removed_intervals
        // if the interval is in original, add to removed_intervals
        // if the interval is already in removed_intervals or not found, throw an exception

        if (removed_intervals.contains(key))
        {
            throw std::runtime_error("Interval has already been removed");
        }
        if (new_intervals.contains(key))
        {
            new_intervals.erase(key);
            removeFromGoalIntervalIfIsGoal(key);
            return;
        }
        if (modified.contains(key))
        {
            modified.erase(key);
            removed_intervals.insert(key);
            removeFromGoalIntervalIfIsGoal(key);
            return;
        }
        if (original_data.entries.contains(key.loc))
        {
            const auto& entry = original_data.entries.at(key.loc);
            if (entry.intervals.contains(key))
            {
                removed_intervals.insert(key);
                removeFromGoalIntervalIfIsGoal(key);
                return;
            }
        }
        throw std::runtime_error("Interval not found in any source");
    }


    /* conflict reasoning */

    // remove an interval (because an interval is now entirely invalid) and update all transitions to/from it
    IntervalModificationResult invalidateInterval(const SIPPIntervalKey& key);

    // shrink an interval's start_t by delay_time, and update all transitions to/from it
    IntervalModificationResult shrinkIntervalFront(const SIPPIntervalKey& key, int delay_time);

    // shrink an interval's end_t by delay_time, and update all transitions to/from it
    IntervalModificationResult shrinkIntervalBack(const SIPPIntervalKey& key, int delay_time);

    // split an interval into two by given conflict_start and conflict_end time, and update all transitions to/from it
    IntervalSplitResult splitInterval(const SIPPIntervalKey& key, int conflict_start, int conflict_end);

    // apply an unsafe transition from this interval to a child interval, specified by the transition's end loc and time
    // if a corresponding transition exist (where the transition's departure_start <= unsafe_start < departure_end),
    // then the transition is split; if the first split (the front one) has length 0, then the child of this transition is affected
    IntervalModificationResult applyUnsafeTransition(const SIPPIntervalKey& key, int transition_end_loc, int unsafe_start, int unsafe_end);

    // update all affected child intervals (by delay or invalidation) and return the result
    // a child interval is updated/affected only if no more transition to it can provide its current start_t
    ChildIntervalUpdateResult updateAffectedChildIntervals(const std::vector<SIPPIntervalKey>& affected_children);

    // identify all affected intervals in the original SIPPData by the given unsafe intervals (vert conflicts)
    // this is the first step in a conflict reasoning call
    std::vector<IntervalConflictData> identifyAffectedIntervals(const std::vector<UnsafeInterval>& unsafe_intervals) const;

    // identify all child intervals affected by unsafe transitions (edge conflicts)
    // transition conflicts only affect child intervals
    std::vector<SIPPIntervalKey> identifyTransitionAffectedIntervals(const std::vector<UnsafeTransition>& unsafe_transitions);

    // apply all identified conflicts (SIPP interval & list of unsafe intervals),
    // return the initial outcomes (immediate result from the unsafe intervals) and affected children
    // this is the second step in conflict reasoning, called after affected intervals are identified
    std::pair<PartialDelayReasoningResult, std::vector<SIPPIntervalKey>> applyUnsafeIntervals(const std::vector<IntervalConflictData>& conflicts_data);

    // iteratively identify all children that have lost all transitions to its start_t, and update them by shrinking or invalidating
    PartialDelayReasoningResult checkForDelays(std::vector<SIPPIntervalKey> initial_affected);

    // propagate the affected children downwards until the frontier is empty, and return the result
    // at each round, update and check for affected children, then for all that is actually
    // delayed or invalidated, use shrinkIntervalFront or invalidateInterval to update them,
    // then return the frontier for the next round as well as all delay of this round
    // this is the third and last step in conflict reasoning, param of this is from the second step's outcome
    std::pair<PartialDelayReasoningResult, std::vector<SIPPIntervalKey>> partialResultByPropagatingChildren(const std::vector<SIPPIntervalKey>& current_frontier);

    // identify the final goal interval and the delay by comparing it against the goal interval in the original data
    std::pair<std::optional<SIPPIntervalKey>, int> identifyFinalGoalIntervalAndDelay() const;

    bool delayReasoningPerformed;
    bool delayReasoningCompleted;

public:
    // perform the actual delay reasoning
    DelayReasoningResult performDelayReasoning(const std::vector<UnsafeInterval>& unsafe_intervals, std::vector<UnsafeTransition> unsafe_transitions);
};

inline std::ostream& operator<<(std::ostream& os, const SIPPIntervalDelay& delay)
{
    os << "Interval: " << delay.orig << ", After Delay: " << delay.after_delay << ", Delay: " << delay.delay;
    return os;
}

inline std::ostream& operator<<(std::ostream& os, const PartialDelayReasoningResult& result)
{
    os << "DelayReasoningResult:" << std::endl;
    os << "\tDelayed Intervals:" << std::endl;
    for (const auto& delayed : result.delayed | std::views::values)
    {
        os << "\t\t" << delayed << std::endl;
    }
    os << "\tInvalidated Intervals:" << std::endl;
    for (const auto& invalidated : result.invalidated)
    {
        os << "\t\t" << invalidated << std::endl;
    }
    os << "\tSplit Intervals:" << std::endl;
    for (const auto& [key, value] : result.split)
    {
        os << "\t\t" << key << " -> (" << value.first << ", " << value.second << ")" << std::endl;
    }
    return os;
}

inline std::ostream& operator<<(std::ostream& os, const DelayReasoningResult& result)
{
    os << "DelayReasoningResult:" << std::endl;
    os << "\tDelayed Intervals:" << std::endl;
    for (const auto& delayed : result.delayed | std::views::values)
    {
        os << "\t\t" << delayed << std::endl;
    }
    os << "\tInvalidated Intervals:" << std::endl;
    for (const auto& invalidated : result.invalidated)
    {
        os << "\t\t" << invalidated << std::endl;
    }
    os << "\tSplit Intervals:" << std::endl;
    for (const auto& [key, value] : result.split)
    {
        os << "\t\t" << key << " -> (" << value.first << ", " << value.second << ")" << std::endl;
    }
    if (result.final_goal_interval.has_value())
    {
        os << "\tFinal Goal Interval: " << result.final_goal_interval.value() << ", Delay at Goal: " << result.delay_at_goal << std::endl;
    }
    else
    {
        os << "\tFinal Goal Interval: None (goal unreachable or infeasible)" << std::endl;
    }
    return os;
}
#endif //SIPP_CBS_SIPPDELAYREASONING_HPP
