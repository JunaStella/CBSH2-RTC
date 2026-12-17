//
// Created by User on 12/02/2026.
//

#include "ISIPP_Tree.hpp"

#include <cassert>
#include <iostream>
#include <queue>
#include <stacktrace>

#include "ISIPP_Problem.hpp"
#include "ISIPP_DelayReasoning.hpp"

SIPPTransition::SIPPTransition(
    const SIPPIntervalKey from_interval, const SIPPIntervalKey to_interval,
    const int departure_start, const int departure_end,
    const int arrival_start, const int arrival_end)
{
    this->from_interval = from_interval;
    this->to_interval = to_interval;
    this->departure_start = departure_start;
    this->departure_end = departure_end;
    this->arrival_start = arrival_start;
    this->arrival_end = arrival_end;
}

SIPPInterval::SIPPInterval(int loc, int start_t, int end_t)
{
    this->loc = loc;
    this->start_t = start_t;
    this->end_t = end_t;
}

ConflictIntervalRelationship SIPPInterval::checkConflict(const UnsafeInterval& unsafe_interval) const
{
    return checkConflict(unsafe_interval.start_t, unsafe_interval.end_t);
}

ConflictIntervalRelationship SIPPInterval::checkConflict(int unsafe_start, int unsafe_end) const
{
    if (unsafe_start < unsafe_end && unsafe_end <= this->start_t && this->start_t < this->end_t)
    {
        return BEFORE_NO_OVERLAP;
    }
    else if (unsafe_start <= this->start_t && this->start_t < unsafe_end && unsafe_end < this->end_t)
    {
        return LATER_START;
    }
    else if (this->start_t < unsafe_start && unsafe_start < unsafe_end && unsafe_end < this->end_t)
    {
        return SPLIT;
    }
    else if (this -> start_t < unsafe_start && unsafe_start < this->end_t && this->end_t <= unsafe_end)
    {
        return EARLIER_END;
    }
    else if (unsafe_start <= this->start_t && this->start_t < this->end_t && this->end_t <= unsafe_end)
    {
        return COVERED;
    }
    else if (this->end_t <= unsafe_start)
    {
        return LATER_NO_OVERLAP;
    }
    else
    {
        //error, this should not happen
        std::cerr << "Error: checkConflict called with invalid intervals" << std::endl;
        std::cerr << "Interval: [" << this->start_t << ", " << this->end_t << "], Unsafe Interval: [" << unsafe_start << ", " << unsafe_end << "]" << std::endl;
        throw std::runtime_error("checkConflict got interval that doesn't have a reasonable relationship");
    }
}

void SIPPInterval::addFromParentTransition(const SIPPTransition& transition)
{
    const SIPPTransitionKey key = transition.getKey();

    // add the key & transition to the map
    if (!this->all_from_parents.try_emplace(key, transition).second)
    {
        // if key collision but transition different, throw an error
        if (this->all_from_parents.at(key) != transition)
        {
            std::cerr << "Error: adding from-parent transition with same key but different transition" << std::endl;
            std::cerr << "Existing transition: " << this->all_from_parents.at(key) << std::endl;
            std::cerr << "New transition: " << transition << std::endl;
            std::cerr << "Interval: " << *this << std::endl;
            throw std::runtime_error("Adding from-parent transition with same key but different transition");
        }
        // else just ignore, because the transition is already in the map
        return;
    }

    // insert the key into the sorted vector using bisection
    // list remain sorted by time (so that later we can use first of the list to update start_t of the interval)
    auto it = std::lower_bound(this->sorted_keys_from_parents.begin(), this->sorted_keys_from_parents.end(), key,
        [](const SIPPTransitionKey& a, const SIPPTransitionKey& b) {
            return a.arrival_start < b.arrival_start;
        });
    this->sorted_keys_from_parents.insert(it, key);
}

void SIPPInterval::addToChildTransition(const SIPPTransition& transition)
{
    const SIPPTransitionKey key = transition.getKey();

    // add the key & transition to the map
    if (!this->all_to_children.try_emplace(key, transition).second)
    {
        // if key collision but transition different, throw an error
        if (this->all_to_children.at(key) != transition)
        {
            std::cerr << "Error: adding to-child transition with same key but different transition" << std::endl;
            std::cerr << "Existing transition: " << this->all_to_children.at(key) << std::endl;
            std::cerr << "New transition: " << transition << std::endl;
            std::cerr << "Interval: " << *this << std::endl;
            throw std::runtime_error("Adding to-child transition with same key but different transition");
        }
        // else just ignore, because the transition is already in the map
        return;
    }

    // insert the key into the vector; for parent side we do not need to sort
    // because we only use it for iterating through transitions
    this->sorted_keys_to_children.push_back(key);
}

int SIPPInterval::getSupportingTransitionCount() const
{
    // count all transitions with earliest arrival = this->start_t
    // since the keys are sorted we can stop on the first that isn't
    int count = 0;
    for (const auto& key : this->sorted_keys_from_parents)
    {
        if (key.arrival_start == this->start_t)
        {
            ++count;
        }
        else
        {
            break;
        }
    }
    return count;
}

void SIPPInterval::replaceFromParentTransition(const SIPPTransition& old_transition,
                                               const SIPPTransition& new_transition)
{
    // remove the old transition from the map and vector
    try
    {
        this->dropFromParentTransition(old_transition);
    }
    catch (const std::runtime_error& e)
    {
        std::cerr << "Error while replacing from-parent transition: " << e.what() << std::endl;
        std::cerr << "Old transition: " << old_transition << std::endl;
        std::cerr << "New transition: " << new_transition << std::endl;
        std::cerr << "Interval: " << *this << std::endl;
        throw;
    }
    // add new transition to the map and sorted vector
    this->addFromParentTransition(new_transition);
}

void SIPPInterval::replaceToChildTransition(const SIPPTransition& old_transition, const SIPPTransition& new_transition)
{
    // remove the old transition from the map and vector
    try
    {
        this->dropToChildTransition(old_transition);
    }
    catch (const std::runtime_error& e)
    {
        std::cerr << "Error while replacing to-child transition: " << e.what() << std::endl;
        std::cerr << "Old transition: " << old_transition << std::endl;
        std::cerr << "New transition: " << new_transition << std::endl;
        std::cerr << "Interval: " << *this << std::endl;
        throw;
    }
    // add new transition to the map and vector
    this->addToChildTransition(new_transition);
}

void SIPPInterval::dropFromParentTransition(const SIPPTransition& transition)
{
    // find transition in the map and remove it
    const SIPPTransitionKey key = transition.getKey();
    if (!this->all_from_parents.contains(key))
    {
        std::cerr << "Transition key not found in from-parent transitions" << std::endl;
        std::cerr << "Transition: " << transition << std::endl;
        std::cerr << "Interval: " << *this << std::endl;
        throw std::runtime_error("Transition key not found in from-parent transition map");
    }

    // find transition in the sorted vector and remove it
    const auto it = std::ranges::find(
        this->sorted_keys_from_parents, key);
    if (it == this->sorted_keys_from_parents.end())
    {
        std::cerr << "Transition key not found in from-parent transitions" << std::endl;
        std::cerr << "Transition: " << transition << std::endl;
        std::cerr << "Interval: " << *this << std::endl;
        throw std::runtime_error("Transition key not found in from-parent transition key list");
    }
    this->all_from_parents.erase(key);
    this->sorted_keys_from_parents.erase(it);
}

void SIPPInterval::dropToChildTransition(const SIPPTransition& transition)
{
    // find transition in the map and remove it
    const SIPPTransitionKey key = transition.getKey();
    if (!this->all_to_children.contains(key))
    {
        std::cerr << "Transition key not found in to-child transitions" << std::endl;
        std::cerr << "Transition: " << transition << std::endl;
        std::cerr << "Interval: " << *this << std::endl;
        throw std::runtime_error("Transition key not found in to-child transition map");
    }

    // find transition in the vector and remove it
    const auto it = std::ranges::find(
        this->sorted_keys_to_children, key);
    if (it == this->sorted_keys_to_children.end())
    {
        std::cerr << "Transition key not found in to-child transitions" << std::endl;
        std::cerr << "Transition: " << transition << std::endl;
        std::cerr << "Interval: " << *this << std::endl;
        throw std::runtime_error("Transition key not found in to-child transition key list");
    }
    this->all_to_children.erase(key);
    this->sorted_keys_to_children.erase(it);
}

std::optional<SIPPTransition> SIPPInterval::getTransitionForEarliestArrival() const
{
    if (this->sorted_keys_from_parents.empty())
    {
        return std::nullopt;
    }
    const SIPPTransitionKey& earliest_key = this->sorted_keys_from_parents.front();
    const SIPPTransition& earliest_transition = this->all_from_parents.at(earliest_key);
    return earliest_transition;
}

SIPPEntry::SIPPEntry(int loc, int start_t, int end_t)
{
    this->loc = loc;
    this->intervals = std::unordered_map<SIPPIntervalKey, SIPPInterval, SIPPIntervalKey::Hash>();
    this->interval_keys = std::list<SIPPIntervalKey>();

    // create a default interval for this location, which is the entire time range from start_t to end_t
    SIPPIntervalKey default_key(loc, start_t);
    SIPPInterval default_interval(loc, start_t, end_t);
    this->intervals.insert({default_key, default_interval});
    this->interval_keys.push_back(default_key);
}

std::optional<SIPPInterval> SIPPEntry::findIntervalContaining(int t) const
{
    // use bisection to find last interval starting before t
    const auto it = std::upper_bound(
        this->interval_keys.begin(), this->interval_keys.end(), t,
        [this](const int _t, const SIPPIntervalKey& key) {
            return _t < key.start_t;
        });
    if (it == this->interval_keys.begin())
    {
        // no interval starts before t, so no interval can contain t
        return std::nullopt;
    }
    // get the interval key just before the upper bound
    const SIPPIntervalKey& key = *(std::prev(it));
    const SIPPInterval& interval = this->intervals.at(key);
    if (interval.start_t <= t && t < interval.end_t)
    {
        return interval;
    }
    else
    {
        return std::nullopt;
    }
}

SIPPEntry::SIPPEntry(int loc)
{
    this->loc = loc;
    this->intervals = std::unordered_map<SIPPIntervalKey, SIPPInterval, SIPPIntervalKey::Hash>();
    this->interval_keys = std::list<SIPPIntervalKey>();
}

SIPPEntry::SIPPEntry(SIPPInterval initial_interval)
{
    this->loc = initial_interval.loc;
    this->intervals = std::unordered_map<SIPPIntervalKey, SIPPInterval, SIPPIntervalKey::Hash>();
    this->interval_keys = std::list<SIPPIntervalKey>();

    SIPPIntervalKey key = initial_interval.getKey();
    this->intervals.insert({key, initial_interval});
    this->interval_keys.push_back(key);
}

SIPPData::SIPPData(const Problem& problem, int max_t, int start_loc, int goal_loc): problem(problem)
{
    this->start_loc = start_loc;
    this->goal_loc = goal_loc;
    this->max_t = max_t;

    // initialization: assume no moving obstacles initially
    // thus we can use a BFS traversal to fill all locations each with a single interval
    // as well as the transitions between adjacent locations (also just one for each pair)

    std::queue<int> open;
    std::unordered_set<int> closed;
    open.push(start_loc);

    // to store the initial intervals for each location; to be copied into SIPPEntries later
    std::unordered_map<int, SIPPInterval> initial_intervals;
    // create the initial position's interval, which spans the full t range
    initial_intervals.insert({start_loc, SIPPInterval(start_loc, 0, max_t)});
    while (!open.empty())
    {
        /*
         * for each location, check all its connected locations (neighbours);
         * neighbour locations are added to queue if not yet visited (not in closed set)
         *
         * If the neighbour has not yet seen this location, add a transition from this location to the neighbour.
         * The transition span is from start_t to max_t-(transition cost) for departure, and from start_t+(transition cost) to max_t for arrival.
         *
         * If neighbour has just been initialized, it's start_t would also be set to this transition's earliest arrivial time;
         * else update start_t if this transition's arrival time is earlier.
         *
         * If a neighbour's start_t is updated, we need to update the seen_parents of immediate children of this neighbour interval
         * to make sure they can match properly
         *
         * This would create an interval for all reachable locations from start,
         * as well as adding one single transition for each direction between two locations
         */

        int cur_loc = open.front();
        open.pop();

        // retrieve the interval for this location (should always exist
        // because we add it when we first expand one of it's parent)
        assert(initial_intervals.contains(cur_loc));
        SIPPInterval& this_interval = initial_intervals.at(cur_loc);

        // create neighbours for this location if they can be reached within the max_t time limit
        auto neighbours = problem.getConnected(cur_loc);
        for (auto neighbour: neighbours)
        {
            auto time_cost = problem.getTransitionCost(cur_loc, neighbour);
            auto arrival_time = this_interval.start_t + time_cost;
            if (arrival_time >= max_t)
            {
                // neighbour is not reachable within the max_t time limit, skip it
                continue;
            }

            // initialize interval if not yet created
            if (!initial_intervals.contains(neighbour))
            {
                initial_intervals.insert({neighbour, SIPPInterval(neighbour, arrival_time, max_t)});
            }

            // retrieve interval for neighbour (should always exist now)
            // by ref so we can update the transitions and start_t of the neighbour interval if needed
            SIPPInterval& neighbour_interval = initial_intervals.at(neighbour);

            // create transition from this location to neighbour
            SIPPTransition transition(
                this_interval.getKey(), neighbour_interval.getKey(),
                this_interval.start_t, max_t - time_cost,
                this_interval.start_t + time_cost, max_t
            );

            // insert the transition to both side (as a to-children transition on this side, and
            // as a from-parent on the neighbour's side)
            neighbour_interval.addFromParentTransition(transition);
            this_interval.addToChildTransition(transition);

            // update neighbour start_t if the arrivial_start in transition is smaller
            neighbour_interval.start_t =
                std::min(neighbour_interval.start_t, transition.arrival_start);

            // if neighbour location not in closed, add into both open and closed
            if (!closed.contains(neighbour))
            {
                open.push(neighbour);
                closed.insert(neighbour);
            }
        }
    }

    // convert the interval map to a map of entries using its special constructor
    std::unordered_map<int, SIPPEntry> entries_by_loc;
    for (const auto& [loc, interval] : initial_intervals)
    {
        SIPPEntry entry(interval);
        entries_by_loc.insert({loc, entry});
    }

    this->entries = entries_by_loc;
}

SIPPData::SIPPData(IncrementalIntervalModification& mod): problem(mod.original_data.problem)
{
    if (!mod.delayReasoningCompleted)
    {
        throw std::runtime_error("Error: no reasoning has been performed yet, cannot construct new SIPPData");
    }
    // first perform an explicit copy, but skipping any entry in removed_intervals, and replacing any entry in modified with the modified version
    std::unordered_map<int, SIPPEntry> entries_by_loc;
    for (const auto& [loc, entry] : mod.original_data.entries)
    {
        // create a new entry for this location, but only include intervals that are not in removed
        SIPPEntry new_entry(loc);
        for (const auto& [key, interval] : entry.intervals)
        {
            if (mod.removed_intervals.contains(key))
            {
                continue; // skip this interval
            }
            else if (mod.modified.contains(key))
            {
                // replace with modified interval
                const auto& modified_interval = mod.modified.at(key);
                new_entry.addInterval(modified_interval);
            }
            else
            {
                // copy the original interval
                new_entry.addInterval(interval);
            }
        }
        entries_by_loc.insert({loc, new_entry});
    }
    // then, add all new intervals into the corresponding entries
    for (const auto& [key, interval] : mod.new_intervals)
    {
        if (!entries_by_loc.contains(key.loc))
        {
            // create a new entry for this location if it doesn't exist
            SIPPEntry new_entry(interval);
            entries_by_loc.insert({key.loc, new_entry});
        }
        else
        {
            // add the new interval to the existing entry
            auto& entry = entries_by_loc.at(key.loc);
            entry.addInterval(interval);
        }
    }

    this->start_loc = mod.original_data.start_loc;
    this->goal_loc = mod.original_data.goal_loc;
    this->max_t = mod.original_data.max_t;
    this->entries = entries_by_loc;
}

SIPPData::SIPPData(const SIPPData& other): problem(other.problem)
{
    this->start_loc = other.start_loc;
    this->goal_loc = other.goal_loc;
    this->max_t = other.max_t;
    // basically copies the loc-entry map explicitly
    for (const auto& [loc, entry] : other.entries)
    {
        SIPPEntry entry_copy(entry);
        this->entries.insert({loc, entry_copy});
    }
}

std::optional<SIPPInterval> SIPPData::getGoalInterval() const
{
    if (!this->entries.contains(this->goal_loc))
    {
        return std::nullopt;
    }
    auto& goal_entry = this->entries.at(this->goal_loc);
    auto goal_interval = goal_entry.findIntervalContaining(this->max_t-1);
    return goal_interval;
}
