//
// Created by User on 12/08/2026.
//


#include "ISIPP_DelayReasoning.hpp"

#include <iostream>
#include <queue>

#include "ISIPP_Problem.hpp"

IntervalModificationResult IncrementalIntervalModification::invalidateInterval(const SIPPIntervalKey& key)
{
    // all transitions bothways become invalid; all childs referred to requires update
    auto& interval = getIntervalRef(key);
    std::vector<SIPPIntervalKey> affected_children;
    auto interval_key = interval.getKey();

    // to-child
    std::vector<SIPPTransitionKey> deferred_removal;
    for (const auto& transition_key: interval.sorted_keys_to_children)
    {
        const auto& transition = interval.all_to_children.at(transition_key);
        affected_children.push_back(transition.to_interval);
        // remove from child
        auto& child_interval = getIntervalRef(transition.to_interval);
        child_interval.dropFromParentTransition(transition);
        deferred_removal.push_back(transition_key);
    }
    // remove from this interval
    for (const auto& transition_key: deferred_removal)
    {
        interval.dropToChildTransition(interval.all_to_children.at(transition_key));
    }

    // from-parent
    deferred_removal.erase(deferred_removal.begin(), deferred_removal.end());
    for (const auto& transition_key: interval.sorted_keys_from_parents)
    {
        const auto& transition = interval.all_from_parents.at(transition_key);
        // parents don't need to be updated because invalidating their child
        // does not affect a parent's supporting transitions

        // remove from parent
        auto& parent_interval = getIntervalRef(transition.from_interval);
        parent_interval.dropToChildTransition(transition);
        deferred_removal.push_back(transition_key);
    }

    // remove from this interval
    for (const auto& transition_key: deferred_removal)
    {
        interval.dropFromParentTransition(interval.all_from_parents.at(transition_key));
    }
    removeInterval(interval_key);
    return {.modified_interval = interval_key, .possibly_affected_children = affected_children};
}

IntervalModificationResult IncrementalIntervalModification::shrinkIntervalFront(const SIPPIntervalKey& key,
    int delay_time)
{
    auto& interval = getIntervalRef(key);

    // shrinking the start interval at time 0 is an error because no two agent are allowed to overlap at start
    if (interval.loc == this->original_data.start_loc && interval.start_t == 0)
    {
        throw std::runtime_error("Cannot shrink the start interval at time 0");
    }

    int new_start_t = interval.start_t + delay_time;
    interval.start_t = new_start_t;

    // since interval key is based on start_t, we need to get the new key after updating start_t
    // this will be used to update all transition references
    SIPPIntervalKey new_key = interval.getKey();

    // check to-child transitions; affected if transition's departure_start < new_start_t
    std::vector<SIPPIntervalKey> affected_children;
    std::vector<SIPPTransition> deferred_removal;
    std::vector<std::pair<SIPPTransition, SIPPTransition>> deferred_updates;
    for (const auto& transition_key : interval.sorted_keys_to_children)
    {
        auto& transition = interval.all_to_children.at(transition_key);
        if (transition.departure_start < new_start_t)
        {
            // if departure_end < new_start_t, then the transition is invalid and should be removed
            if (transition.departure_end <= new_start_t)
            {
                // remove from child
                auto& child_interval = getIntervalRef(transition.to_interval);
                child_interval.dropFromParentTransition(transition);
                // defer removal on this side
                deferred_removal.push_back(transition);
            }
            else
            {
                // else it is still valid but shrunk, so we need to update the transition's departure_start to new_start_t
                int transition_cost = transition.arrival_start - transition.departure_start;
                int new_departure_start = new_start_t;
                int new_departure_end = transition.departure_end;
                int new_arrival_start = new_departure_start + transition_cost;
                int new_arrival_end = transition.arrival_end;
                // since the key on this side may change (due to start_t being part of the interval key),
                // we need to create the transition with new key

                SIPPTransition new_transition(
                    interval.getKey(), transition.to_interval,
                    new_departure_start, new_departure_end,
                    new_arrival_start, new_arrival_end
                );
                // update on child side
                auto& child_interval = getIntervalRef(transition.to_interval);
                child_interval.replaceFromParentTransition(transition, new_transition);
                // defer update on this side
                deferred_updates.push_back({transition, new_transition});
            }
            // in either case, the child interval is affected
            affected_children.push_back(transition.to_interval);
        }
        else
        {
            // the transition is not affected, however since the key of this interval may change,
            // we need to re-write the transition to use the new key (with updated start_t)
            transition.from_interval = interval.getKey();
            // we'd also get the transition from child side and replace their from_interval
            auto& child_interval = getIntervalRef(transition.to_interval);
            auto& child_transition = child_interval.all_from_parents.at(transition.getKey());
            child_transition.from_interval = interval.getKey();
        }
    }
    // run all deferred removals and updates on this side
    for (const auto& transition : deferred_removal)
    {
        interval.dropToChildTransition(transition);
    }
    for (const auto& [old_transition, new_transition] : deferred_updates)
    {
        interval.replaceToChildTransition(old_transition, new_transition);
    }

    // from-parent transitions; affected if transition's arrival_start < new_start_t, invalid if arrival_end < new_start_t
    deferred_removal.erase(deferred_removal.begin(), deferred_removal.end());
    deferred_updates.erase(deferred_updates.begin(), deferred_updates.end());
    for (const auto& transition_key : interval.sorted_keys_from_parents)
    {
        auto& transition = interval.all_from_parents.at(transition_key);
        if (transition.arrival_start < new_start_t)
        {
            // if arrival_end < new_start_t, then the transition is invalid and should be removed
            if (transition.arrival_end <= new_start_t)
            {
                // remove from parent
                auto& parent_interval = getIntervalRef(transition.from_interval);
                parent_interval.dropToChildTransition(transition);
                // defer removal on this side
                deferred_removal.push_back(transition);
            }
            else
            {
                // else it is still valid but shrunk, so we need to update the transition's arrival_start to new_start_t
                int transition_cost = transition.arrival_start - transition.departure_start;
                int new_arrival_start = new_start_t;
                int new_arrival_end = transition.arrival_end;
                int new_departure_start = new_arrival_start - transition_cost;
                int new_departure_end = transition.departure_end;
                SIPPTransition new_transition(
                    transition.from_interval, new_key,
                    new_departure_start, new_departure_end,
                    new_arrival_start, new_arrival_end
                );
                // update on parent side
                auto& parent_interval = getIntervalRef(transition.from_interval);
                parent_interval.replaceToChildTransition(transition, new_transition);
                // defer update on this side
                deferred_updates.push_back({transition, new_transition});
            }
            // parent interval is not recorded as affected because we do not need to propagate delay upwards
        }
        else
        {
            // key change but transition is not affected, update transition's to_interval on both side
            transition.to_interval = new_key;
            auto& parent_interval = getIntervalRef(transition.from_interval);
            auto& parent_transition = parent_interval.all_to_children.at(transition.getKey());
            parent_transition.to_interval = new_key;
        }
    }
    // run all deferred removals and updates on this side
    for (const auto& transition : deferred_removal)
    {
        interval.dropFromParentTransition(transition);
    }
    for (const auto& [old_transition, new_transition] : deferred_updates)
    {
        interval.replaceFromParentTransition(old_transition, new_transition);
    }

    // since interval's start_t is updated, we need to
    // replace the entry by effectively mark the old key as invalidated,
    // and add the new key to modified (so that later retrieval can use new key)
    if (new_key != key)
    {
        this->addInterval(interval);
        this->removeInterval(key);
    }

    // the interval itself should also be queued as potentially affected, because
    // it may have lost its earliest arrival time due to the delay
    affected_children.push_back(new_key);

    return {.modified_interval = new_key, .possibly_affected_children = affected_children};
}

IntervalModificationResult IncrementalIntervalModification::shrinkIntervalBack(const SIPPIntervalKey& key,
    int delay_time)
{
    auto& interval = getIntervalRef(key);
    int new_end_t = interval.end_t - delay_time;

    // basically same idea as shrink front, but checks the end times for affected transitions

    // to-children; affected if departure_end > new_end_t, invalid if departure_start > new_end_t
    std::vector<SIPPIntervalKey> affected_children;
    std::vector<SIPPTransition> deferred_removal;
    std::vector<std::pair<SIPPTransition, SIPPTransition>> deferred_updates;
    for (const auto& transition_key : interval.sorted_keys_to_children)
    {
        const auto& transition = interval.all_to_children.at(transition_key);
        if (transition.departure_end > new_end_t)
        {
            if (transition.departure_start >= new_end_t)
            {
                // completely invalid, remove from child
                auto& child_interval = getIntervalRef(transition.to_interval);
                child_interval.dropFromParentTransition(transition);
                deferred_removal.push_back(transition);
            }
            else
            {
                // shrunk, update departure_end to new_end_t
                int transition_cost = transition.arrival_start - transition.departure_start;
                int new_departure_start = transition.departure_start;
                int new_departure_end = new_end_t;
                int new_arrival_start = new_departure_start + transition_cost;
                int new_arrival_end = new_departure_end + transition_cost;
                SIPPTransition new_transition(
                    transition.from_interval, transition.to_interval,
                    new_departure_start, new_departure_end,
                    new_arrival_start, new_arrival_end
                );
                // update on child side
                auto& child_interval = getIntervalRef(transition.to_interval);
                child_interval.replaceFromParentTransition(transition, new_transition);
                // defer update on this side
                deferred_updates.push_back({transition, new_transition});
            }
            // in either case, the child interval is affected
            affected_children.push_back(transition.to_interval);
        }
    }
    // run all deferred removals and updates on this side
    for (const auto& transition : deferred_removal)
    {
        interval.dropToChildTransition(transition);
    }
    for (const auto& [old_transition, new_transition] : deferred_updates)
    {
        interval.replaceToChildTransition(old_transition, new_transition);
    }

    // from-parents; affected if arrival_end > new_end_t, invalid if arrival_start > new_end_t
    deferred_removal.erase(deferred_removal.begin(), deferred_removal.end());
    deferred_updates.erase(deferred_updates.begin(), deferred_updates.end());
    for (const auto& transition_key : interval.sorted_keys_from_parents)
    {
        const auto& transition = interval.all_from_parents.at(transition_key);
        if (transition.arrival_end > new_end_t)
        {
            if (transition.arrival_start >= new_end_t)
            {
                // completely invalid, remove from parent
                auto& parent_interval = getIntervalRef(transition.from_interval);
                parent_interval.dropToChildTransition(transition);
                deferred_removal.push_back(transition);
            }
            else
            {
                // shrunk, update arrival_end to new_end_t
                int transition_cost = transition.arrival_start - transition.departure_start;
                int new_arrival_start = transition.arrival_start;
                int new_arrival_end = new_end_t;
                int new_departure_start = new_arrival_start - transition_cost;
                int new_departure_end = new_arrival_end - transition_cost;
                SIPPTransition new_transition(
                    transition.from_interval, transition.to_interval,
                    new_departure_start, new_departure_end,
                    new_arrival_start, new_arrival_end
                );
                // update on parent side
                auto& parent_interval = getIntervalRef(transition.from_interval);
                parent_interval.replaceToChildTransition(transition, new_transition);
                // defer update on this side
                deferred_updates.push_back({transition, new_transition});
            }
            // parent interval is not recorded as affected because we do not need to propagate delay upwards
        }
    }
    // run all deferred removals and updates on this side
    for (const auto& transition : deferred_removal)
    {
        interval.dropFromParentTransition(transition);
    }
    for (const auto& [old_transition, new_transition] : deferred_updates)
    {
        interval.replaceFromParentTransition(old_transition, new_transition);
    }

    // finally, update the interval's end_t
    interval.end_t = new_end_t;

    return {.modified_interval = interval.getKey(), .possibly_affected_children = affected_children};
}

IntervalSplitResult IncrementalIntervalModification::splitInterval(const SIPPIntervalKey& key, int conflict_start,
    int conflict_end)
{
    /*
     * Split is handled by first creating an copy for the second half with start_t = conflict_end and end_t = original end_t,
     * then copying all transitions to/from the original interval to it and clamping them (and removing any invalid)
     *
     * Then, the original interval is shrunk from back to have end_t = conflict_start,
     * and all transitions to/from it are updated accordingly (by using shrinkIntervalBack)
     *
     * Propagation only happens for those returned as affected by shrinkIntervalBack.
     */
    auto& original_interval = getIntervalRef(key);
    SIPPInterval second_half(original_interval.loc, conflict_end, original_interval.end_t);

    // if a transition is entirely in the second half, then inserting it before the
    // first half is shrink will result in a duplicate
    // thus we'd defer all transition edits on second half until after the first half is shrunk
    std::vector<std::pair<SIPPIntervalKey, SIPPTransition>> all_to_add_to_children;
    std::vector<std::pair<SIPPIntervalKey, SIPPTransition>> all_to_add_from_parents;

    // for all to-child transitions, add them to second half if their departure end > second_half.start_t,
    // and clamp them if their departure start < second_half.start_t
    // (the departure end can't be over second_half.end_t because transition is derived from original end_t which = second_half.end_t)
    for (const auto& transition_key : original_interval.sorted_keys_to_children)
    {
        auto& transition = original_interval.all_to_children.at(transition_key);
        // add if departure_end > second_half.start_t
        if (transition.departure_end > second_half.start_t)
        {
            // need to clamp if departure_start < second_half.start_t
            if (transition.departure_start < second_half.start_t)
            {
                int transition_cost = transition.arrival_start - transition.departure_start;
                int new_departure_start = second_half.start_t;
                int new_departure_end = transition.departure_end;
                int new_arrival_start = new_departure_start + transition_cost;
                int new_arrival_end = transition.arrival_end;
                // since this transition is associated with the second half,
                // we'll need to set the from_interval to be the second half's key
                SIPPTransition new_transition(
                    second_half.getKey(), transition.to_interval,
                    new_departure_start, new_departure_end,
                    new_arrival_start, new_arrival_end
                );
                second_half.addToChildTransition(new_transition);
                // deferred update on child side
                auto& child_interval = getIntervalRef(transition.to_interval);
                all_to_add_to_children.push_back({child_interval.getKey(), new_transition});
            }
            else
            {
                // else just copy and set the from_interval to be the second half's key
                SIPPTransition copied(transition);
                copied.from_interval = second_half.getKey();
                second_half.addToChildTransition(copied);
                auto& child_interval = getIntervalRef(transition.to_interval);
                all_to_add_to_children.push_back({child_interval.getKey(), copied});
            }
        }
    }

    // similarly, copy all from-parent transitions if their arrival_end > second_half.start_t, and clamp if arrival_start < second_half.start_t
    for (const auto& transition_key : original_interval.sorted_keys_from_parents)
    {
        auto& transition = original_interval.all_from_parents.at(transition_key);
        if (transition.arrival_end > second_half.start_t)
        {
            if (transition.arrival_start < second_half.start_t)
            {
                int transition_cost = transition.arrival_start - transition.departure_start;
                int new_arrival_start = second_half.start_t;
                int new_arrival_end = transition.arrival_end;
                int new_departure_start = new_arrival_start - transition_cost;
                int new_departure_end = transition.departure_end;
                SIPPTransition new_transition(
                    transition.from_interval, second_half.getKey(),
                    new_departure_start, new_departure_end,
                    new_arrival_start, new_arrival_end
                );
                second_half.addFromParentTransition(new_transition);
                // deferred update on parent side
                auto& parent_interval = getIntervalRef(transition.from_interval);
                all_to_add_from_parents.push_back({parent_interval.getKey(), new_transition});
            }
            else
            {
                // else just add a copy of the original transition to second half
                SIPPTransition copied(transition);
                copied.to_interval = second_half.getKey();
                second_half.addFromParentTransition(copied);
                auto& parent_interval = getIntervalRef(transition.from_interval);
                all_to_add_from_parents.push_back({parent_interval.getKey(), copied});
            }
        }
    }

    // add the second half to new_intervals
    addInterval(second_half);

    // use the shrinkIntervalBack function to shrink the original interval's end_t to conflict_start, and get the affected children
    auto shrink_result = shrinkIntervalBack(key, original_interval.end_t - conflict_start);

    // finally add the deferred updates to the child/parent intervals
    for (const auto& [interval_key, transition] : all_to_add_to_children)
    {
        auto& interval = getIntervalRef(interval_key);
        interval.addFromParentTransition(transition);
    }
    for (const auto& [interval_key, transition] : all_to_add_from_parents)
    {
        auto& interval = getIntervalRef(interval_key);
        interval.addToChildTransition(transition);
    }

    std::vector<SIPPIntervalKey> affected_children = shrink_result.possibly_affected_children;
    // the second half itself should also be queued as potentially affected,
    // because it starts at a later time and may not have an valid transition to provide its start_t
    affected_children.push_back(second_half.getKey());

    return {.first_half = shrink_result.modified_interval, .second_half = second_half.getKey(), .possibly_affected_children = affected_children};
}

IntervalModificationResult IncrementalIntervalModification::applyUnsafeTransition(const SIPPIntervalKey& key,
    int transition_end_loc, int unsafe_start, int unsafe_end)
{
    std::vector<SIPPIntervalKey> affected_children;
    // find the corresponding transition in the interval's to-child transitions
    auto& interval = getIntervalRef(key);
    for (const auto& transition_key : interval.sorted_keys_to_children)
    {
        const auto& transition = interval.all_to_children.at(transition_key);
        if (transition.to_interval.loc == transition_end_loc && unsafe_start < transition.departure_end && unsafe_end > transition.departure_start)
        {
            int transition_cost = transition.arrival_start - transition.departure_start;
            int first_half_start = transition.departure_start;
            int first_half_end = unsafe_start;
            int second_half_start = unsafe_end;
            int second_half_end = transition.departure_end;
            // remove the original transition from this interval and the child interval
            auto& child_interval = getIntervalRef(transition.to_interval);
            const SIPPIntervalKey from_interval_key = transition.from_interval;
            const SIPPIntervalKey to_interval_key = transition.to_interval;
            child_interval.dropFromParentTransition(transition);
            interval.dropToChildTransition(transition);

            // if first half is empty, then the child is affected; dont add first half and mark it affected
            if (first_half_start == first_half_end)
            {
                affected_children.push_back(to_interval_key);
            }
            else
            {
                // else, add the first half transition to this interval and the child interval
                int first_half_arrival_start = first_half_start + transition_cost;
                int first_half_arrival_end = first_half_end + transition_cost;
                SIPPTransition first_half_transition(
                    from_interval_key, to_interval_key,
                    first_half_start, first_half_end,
                    first_half_arrival_start, first_half_arrival_end
                );
                interval.addToChildTransition(first_half_transition);
                // update the child interval's from-parent transition to be the first half transition
                child_interval.addFromParentTransition(first_half_transition);
            }
            // if second half exist, then add it as a new transition to the child
            if (second_half_start < second_half_end)
            {
                int second_half_arrival_start = second_half_start + transition_cost;
                int second_half_arrival_end = second_half_end + transition_cost;
                SIPPTransition second_half_transition(
                    from_interval_key, to_interval_key,
                    second_half_start, second_half_end,
                    second_half_arrival_start, second_half_arrival_end
                );
                interval.addToChildTransition(second_half_transition);
                // update the child interval's from-parent transition to be the second half transition
                child_interval.addFromParentTransition(second_half_transition);
            }
            break;
        }
    }
    return {.modified_interval = interval.getKey(), .possibly_affected_children = affected_children};
}

static bool is_starting_interval(const SIPPIntervalKey& key, const IncrementalIntervalModification& _this)
{
    return key.loc == _this.original_data.start_loc && key.start_t == 0;
}

ChildIntervalUpdateResult IncrementalIntervalModification::updateAffectedChildIntervals(
    const std::vector<SIPPIntervalKey>& affected_children)
{
    std::vector<DelayedChildIntervalData> delayed;
    std::vector<SIPPIntervalKey> invalidated;

    // loop through all child interval in the list and check start_t
    // since the sorted_keys_from_parents is sorted by arrival_start, we can check the earliest transition to see if it can provide the current start_t
    for (const auto& key : affected_children)
    {
        SIPPInterval& interval = getIntervalRef(key);
        // special handling: the interval at time 0 and start location would always be valid
        // because the agent starts there; thus we skip checking for that interval
        if (is_starting_interval(key, *this))
        {
            continue;
        }

        // if the from-parent transitions are empty, the interval is invalidated
        if (interval.sorted_keys_from_parents.empty())
        {
            invalidated.push_back(key);
        }
        // else, check the earliest transition's arrival_start to see if it can provide the current start_t
        else
        {
            const auto& earliest_transition_key = interval.sorted_keys_from_parents.front();
            const auto& earliest_transition = interval.all_from_parents.at(earliest_transition_key);
            if (earliest_transition.arrival_start > interval.start_t)
            {
                // this shouldn't happen...
                if (earliest_transition.arrival_start >= interval.end_t)
                {
                    throw std::runtime_error("Earliest transition's arrival_start is >= interval's end_t, such a transition shouldn't have existed");
                }

                // the interval is delayed
                int delay_amount = earliest_transition.arrival_start - interval.start_t;
                delayed.push_back({.interval = key, .delay_amount = delay_amount});
            }
        }
    }

    return {.affected_children = delayed, .invalidated_children = invalidated};
}

std::vector<IntervalConflictData> IncrementalIntervalModification::identifyAffectedIntervals(
    const std::vector<UnsafeInterval>& unsafe_intervals) const
{
    // first identify all affected intervals by iterating through the unsafe intervals
    std::unordered_map<SIPPIntervalKey, IntervalConflictData, SIPPIntervalKey::Hash> conflicting_intervals;
    for (auto& unsafe_interval:unsafe_intervals)
    {
        // an interval must have start_t < end_t
        if (unsafe_interval.start_t >= unsafe_interval.end_t)
        {
            throw std::runtime_error("Unsafe interval has start_t >= end_t");
        }
        // if interval is for invalid location, ignore (might be a location that SIPP didn't visit)
        if (!this->original_data.entries.contains(unsafe_interval.loc))
        {
            continue;
        }
        for (auto& loc = this->original_data.entries.at(unsafe_interval.loc);
             const auto& interval : loc.intervals | std::views::values)
        {
            // if any overlap, add or update the conflict data
            if (unsafe_interval.start_t < interval.end_t && interval.start_t < unsafe_interval.end_t)
            {
                auto key = interval.getKey();
                if (conflicting_intervals.contains(key))
                {
                    conflicting_intervals.at(key).unsafe_intervals.push_back(unsafe_interval);
                }
                else
                {
                    conflicting_intervals.insert({key, {
                        .interval = key, .unsafe_intervals = {unsafe_interval}
                    }});
                }
            }
        }
    }

    // then merge the unsafe intervals for each SIPP interval to get final result
    std::vector<IntervalConflictData> result;
    // (unwrap conflicting_intervals to {.interval, .conflicts})
    for (auto& [interval, conflicts] : conflicting_intervals | std::views::values)
    {
        std::ranges::sort(conflicts.begin(), conflicts.end());
        auto out = IntervalConflictData(interval, {});
        for (auto& conflict : conflicts)
        {
            // always add the first one
            if (out.unsafe_intervals.size() == 0)
            {
                // specific check: if the interval is start and
                // first unsafe interval starts at 0, throws error because this is an impossible configuration
                if (conflict.start_t == 0 && interval.loc == this->original_data.start_loc)
                {
                    throw std::runtime_error("Unsafe interval starts at 0 for start location, not solvable");
                }
                out.unsafe_intervals.push_back(conflict);
                continue;
            }
            // else, if the previous one's end time is >= current's start time,
            // merge by setting the end time to current end time
            if (auto& prev = out.unsafe_intervals.at(out.unsafe_intervals.size() - 1);
                prev.end_t >= conflict.start_t)
            {
                prev.end_t = std::max(prev.end_t, conflict.end_t);
            }
            // else, they cant be merged, insert as new
            else
            {
                out.unsafe_intervals.push_back(conflict);
            }
        }
        result.push_back(out);
    }
    return result;
}

std::vector<SIPPIntervalKey> IncrementalIntervalModification::identifyTransitionAffectedIntervals(
    const std::vector<UnsafeTransition>& unsafe_transitions)
{
    std::vector<SIPPIntervalKey> out;
    for (const auto& [from_loc, to_loc, departure_start, departure_end] : unsafe_transitions)
    {
        // each unsafe transition itself must be a valid transition (excluding waiting conflicts where from==to)
        //  for waiting: can just be treated as a split, but we'll ignore that for now
        if (from_loc == to_loc)
        {
            throw std::runtime_error("Error: unsafe transition for waiting (from == to) is not yet implemented");
        }
        if (!this->original_data.problem.isValidTransition(from_loc, to_loc))
        {
            throw std::runtime_error("Error: unsafe transition is for invalid transition");
        }
        // if from_loc or to_loc is not in the original data, then it is not affected (might be a location that SIPP didn't visit)
        if (!this->original_data.entries.contains(from_loc) || !this->original_data.entries.contains(to_loc))
        {
            continue;
        }

        const auto& loc_entry = this->original_data.entries.at(from_loc);
        // loop through all intervals at from_loc, and find the one that overlaps with the unsafe transition
        // i.e. unsafe_start < interval.end_t && interval.start_t < unsafe_end
        for (const auto& interval : loc_entry.intervals | std::views::values)
        {
            if (departure_start < interval.end_t && interval.start_t < departure_end)
            {
                const auto& interval_key = interval.getKey();
                auto [_, modified_children] = this->applyUnsafeTransition(interval_key, to_loc,  departure_start, departure_end);
                out.insert(out.end(), modified_children.begin(), modified_children.end());
            }
        }
    }
    return out;
}

PartialDelayReasoningResult IncrementalIntervalModification::checkForDelays(std::vector<SIPPIntervalKey> initial_affected)
{
    // # of transitions at start_t for each checked interval
    std::unordered_map<SIPPIntervalKey, int, SIPPIntervalKey::Hash> supporting_transition_count;

    // those with no supporting transition at start_t left
    std::unordered_set<SIPPIntervalKey, SIPPIntervalKey::Hash> affected_intervals;
    // BFS visit all transitions with no support, and check if their children are affected
    // a children loses its support transition if that transition is from an unsupported parent
    std::queue<SIPPIntervalKey> frontier;

    // initialization: for each affected, check if they have another valid start_t;
    // if not, they're inserted into affected & frontier;
    // else they're just added to supporting_transition_count with # of remaining interval at start_t
    for (const auto& interval_key : initial_affected)
    {
        // starting interval never loses support because the agent starts there
        if (is_starting_interval(interval_key, *this))
            continue;

        auto& interval = getIntervalRef(interval_key);
        int num_support = interval.getSupportingTransitionCount();
        supporting_transition_count.insert({interval_key, num_support});
        if (num_support == 0)
        {
            affected_intervals.insert(interval_key);
            frontier.push(interval_key);
        }
    }

    // BFS search, pop one from frontier each time, subtract the supporting transition count by 1 for each of it's children
    // if any child has no more supporting transition, add it to affected & frontier unless it's already visited (in affected)
    while (!frontier.empty())
    {
        auto cur_interval_key = frontier.front();
        frontier.pop();
        auto& cur_interval = getIntervalRef(cur_interval_key);
        for (const auto& transition_key : cur_interval.sorted_keys_to_children)
        {
            const auto& transition = cur_interval.all_to_children.at(transition_key);
            auto& child_interval = getIntervalRef(transition.to_interval);
            auto childIntervalKey = child_interval.getKey();
            // if the child interval is already affected, skip
            if (affected_intervals.contains(childIntervalKey))
            {
                continue;
            }
            // if child interval is starting interval, skip (we do not modify starting interval)
            if (is_starting_interval(childIntervalKey, *this))
            {
                continue;
            }
            // if this transition is not a support for the child, skip
            if (transition.arrival_start != childIntervalKey.start_t)
            {
                continue;
            }
            // if not yet in the count map, insert it
            if (!supporting_transition_count.contains(childIntervalKey))
            {
                supporting_transition_count.insert({childIntervalKey, child_interval.getSupportingTransitionCount()});
            }
            // subtract the supporting transition count by 1
            supporting_transition_count.at(childIntervalKey) -= 1;
            // if the supporting transition count is now 0, add it to affected & frontier
            if (supporting_transition_count.at(childIntervalKey) == 0)
            {
                affected_intervals.insert(childIntervalKey);
                frontier.push(childIntervalKey);
            }
        }
    }

    // then, recalculate the earliest arrival time for each affected interval
    // earliest arrival time is the minimum of all arrival_start of from-parent transitions whose from interval is not in affected
    std::unordered_map<SIPPIntervalKey, int, SIPPIntervalKey::Hash> earliest_arrival_time;

    // we initialize by checking all affected against all non-affected interval,
    // if any now has a valid time, they may themselves provide support for other affected intervals.

    // priority queue based on the current value in earliest_arrival_time, so that we can always pop the interval with the earliest arrival time first
    std::priority_queue<std::pair<int, SIPPIntervalKey>, std::vector<std::pair<int, SIPPIntervalKey>>, std::greater<>> pq;

    for (const auto& interval_key : affected_intervals)
    {
        auto& interval = getIntervalRef(interval_key);
        int earliest_arrival = -1;
        // since the sorted_keys_from_parents is sorted by arrival_start,
        // we can just iterate through them and find the first one whose from_interval is not in affected
        for (const auto& transition_key : interval.sorted_keys_from_parents)
        {
            const auto& transition = interval.all_from_parents.at(transition_key);
            // if the from interval is not in affected, then it is a valid transition
            if (!affected_intervals.contains(transition.from_interval))
            {
                if (earliest_arrival == -1)
                {
                    earliest_arrival = transition.arrival_start;
                }
                else
                {
                    earliest_arrival = std::min(earliest_arrival, transition.arrival_start);
                }
            }
        }
        if (earliest_arrival != -1)
        {
            earliest_arrival_time.insert({interval_key, earliest_arrival});
            pq.push({earliest_arrival, interval_key});
        }
    }

    // search (Dijkstra-like) in the priority queue, each time pop the interval with earliest arrival,
    // check all its to-children transitions;
    // for each transition, arrival time is (max(arrival time to this interval, transition departure) + transition cost)
    // if the arrival time to the corresponding destination is earlier than
    // its currently recorded value in earliest_arrival_time, update the record, and add the entry in the priority queue
    while (!pq.empty())
    {
        auto [cur_arrival_time, cur_interval_key] = pq.top();
        pq.pop();
        // if the current arrival time is later than the recorded value, skip (this is an outdated entry in the priority queue)
        if (earliest_arrival_time.at(cur_interval_key) != cur_arrival_time)
        {
            continue;
        }


        // check all it's to-child transitions
        for (auto& cur_interval = getIntervalRef(cur_interval_key);
            const auto& transition_key : cur_interval.sorted_keys_to_children)
        {
            auto& transition = cur_interval.all_to_children.at(transition_key);
            auto& child_interval = getIntervalRef(transition.to_interval);
            // if the child interval is not in affected, skip
            // (because all not-affected intervals already have another valid supporting transition)
            if (!affected_intervals.contains(child_interval.getKey()))
            {
                continue;
            }
            // calculate the departure&arrival time to the child interval through this transition
            int departure_time = std::max(cur_arrival_time, transition.departure_start);

            // we can't depart if the opportunity is already past
            if (departure_time >= transition.departure_end)
            {
                continue;
            }

            int transition_cost = transition.arrival_start - transition.departure_start;
            int arrival_time_to_child = departure_time + transition_cost;

            // and we can't arrive if we're out of time
            if (arrival_time_to_child >= original_data.max_t)
            {
                continue;
            }

            // if the arrival time to the child interval is earlier than the recorded value, update the record and add the entry in the priority queue
            if (!earliest_arrival_time.contains(child_interval.getKey()) || arrival_time_to_child < earliest_arrival_time.at(child_interval.getKey()))
            {
                earliest_arrival_time[child_interval.getKey()] = arrival_time_to_child;
                pq.push({arrival_time_to_child, child_interval.getKey()});
            }
        }
    }

    // finally, for each affected interval, if it has a valid earliest arrival time, then it is delayed; else it is invalidated
    std::unordered_map<SIPPIntervalKey, int, SIPPIntervalKey::Hash> delayed;
    std::unordered_set<SIPPIntervalKey, SIPPIntervalKey::Hash> invalidated;
    for (const auto& interval_key : affected_intervals)
    {
        auto& interval = getIntervalRef(interval_key);
        if (earliest_arrival_time.contains(interval_key))
        {
            int delay_amount = earliest_arrival_time.at(interval_key) - interval.start_t;
            if (delay_amount > 0)
            {
                delayed.insert({interval_key, delay_amount});
            }
        }
        else
        {
            invalidated.insert(interval_key);
        }
    }

    // use shrinkIntervalFront to shrink all delayed intervals
    std::unordered_map<SIPPIntervalKey, SIPPIntervalDelay, SIPPIntervalKey::Hash> delay_result;
    for (const auto& [interval_key, delay_amount] : delayed)
    {
        auto [modified_interval, _] = shrinkIntervalFront(interval_key, delay_amount);
        delay_result.insert({interval_key,
            {.orig = interval_key, .delay = delay_amount, .after_delay = modified_interval}});
    }
    // use invalidateInterval to invalidate all invalidated intervals
    for (const auto& interval_key : invalidated)
    {
        auto invalidate_result = invalidateInterval(interval_key);
    }

    PartialDelayReasoningResult result = {.delayed = delay_result, .invalidated = invalidated, .split = {}};
    return result;
}

std::pair<PartialDelayReasoningResult, std::vector<SIPPIntervalKey>> IncrementalIntervalModification::applyUnsafeIntervals(
    const std::vector<IntervalConflictData>& conflicts_data)
{
    std::unordered_map<SIPPIntervalKey, SIPPIntervalDelay, SIPPIntervalKey::Hash> delayed;
    std::unordered_set<SIPPIntervalKey, SIPPIntervalKey::Hash> invalidated;
    std::unordered_map<SIPPIntervalKey, std::pair<SIPPIntervalKey, SIPPIntervalKey>, SIPPIntervalKey::Hash> split;

    std::unordered_set<SIPPIntervalKey, SIPPIntervalKey::Hash> affected_children;
    // we assume that each interval is guaranteed to be unique, thus we simply
    // iterate through them and perform shrink/split/invalidate as necessary
    for (auto& [interval_key, conflicts]: conflicts_data)
    {
        auto interval = getIntervalRef(interval_key);
        for (auto& conflict : conflicts)
        {
            auto cur_interval_key = interval.getKey();
            // handle conflict by relationship
            const auto& relationship = interval.checkConflict(conflict);
            if (relationship == BEFORE_NO_OVERLAP || relationship == LATER_NO_OVERLAP)
            {
                continue;
            }
            if (relationship == COVERED)
            {
                const auto& [out, affected] = this->invalidateInterval(cur_interval_key);
                affected_children.insert(affected.begin(), affected.end());
                invalidated.insert(cur_interval_key);
                // the entire interval is invalidated, no need to loop further
                break;
            }
            if (relationship == LATER_START)
            {
                int delay_amount = conflict.end_t - interval.start_t;
                const auto& [out, affected] = this->shrinkIntervalFront(cur_interval_key, delay_amount);
                affected_children.insert(affected.begin(), affected.end());
                delayed.insert({cur_interval_key, {.orig = cur_interval_key, .delay = delay_amount, .after_delay = out}});
                // shrinking interval from front can possibly affect the key and cause re-allocation,
                // thus we need to get the interval again
                interval = getIntervalRef(out);
                continue;
            }
            if (relationship == EARLIER_END)
            {
                int shrink_amount = interval.end_t - conflict.start_t;
                const auto& [out, affected] = this->shrinkIntervalBack(cur_interval_key, shrink_amount);
                affected_children.insert(affected.begin(), affected.end());
                // it is not actually delayed, so we do not push to the list
                // (although this may affect child and the child may get pushed later)
                continue;
            }
            if (relationship == SPLIT)
            {
                const auto& [first, second, affected] = this->splitInterval(cur_interval_key, conflict.start_t, conflict.end_t);
                affected_children.insert(affected.begin(), affected.end());
                split.insert({cur_interval_key, {first, second}});
                // since the conflict list is sorted, once a split is done,
                // there can be no more conflict to the first half, so we can now look at only second half
                interval = getIntervalRef(second);
                continue;
            }
        }
    }

    PartialDelayReasoningResult result = {.delayed = delayed, .invalidated = invalidated, .split = split};
    std::vector affected_children_list(affected_children.begin(), affected_children.end());
    return std::make_pair(result, affected_children_list);
}

std::pair<PartialDelayReasoningResult, std::vector<SIPPIntervalKey>> IncrementalIntervalModification::partialResultByPropagatingChildren(
    const std::vector<SIPPIntervalKey>& current_frontier)
{
    std::unordered_map<SIPPIntervalKey, SIPPIntervalDelay, SIPPIntervalKey::Hash> delayed;
    std::unordered_set<SIPPIntervalKey, SIPPIntervalKey::Hash> invalidated;

    std::unordered_set<SIPPIntervalKey, SIPPIntervalKey::Hash> next_frontier;
    ChildIntervalUpdateResult update_result = updateAffectedChildIntervals(current_frontier);
    // handle all delayed
    for (const auto& delayed_child : update_result.affected_children)
    {
        // perform shrink and propagate
        IntervalModificationResult shrink_result = shrinkIntervalFront(delayed_child.interval, delayed_child.delay_amount);
        // insert the delayed child into the result
        delayed.insert({delayed_child.interval, {.orig = delayed_child.interval, .delay = delayed_child.delay_amount, .after_delay = shrink_result.modified_interval}});
        next_frontier.insert(shrink_result.possibly_affected_children.begin(), shrink_result.possibly_affected_children.end());
    }
    // handle all invalidated
    for (const auto& invalidated_child : update_result.invalidated_children)
    {
        // insert the invalidated child into the result
        invalidated.insert(invalidated_child);
        // perform invalidation and propagate
        IntervalModificationResult invalidate_result = invalidateInterval(invalidated_child);
        next_frontier.insert(invalidate_result.possibly_affected_children.begin(), invalidate_result.possibly_affected_children.end());
    }

    PartialDelayReasoningResult step_result = {.delayed = delayed, .invalidated = invalidated, .split = {}};
    std::vector<SIPPIntervalKey> next_frontier_list(next_frontier.begin(), next_frontier.end());
    return std::make_pair(step_result, next_frontier_list);
}

std::pair<std::optional<SIPPIntervalKey>, int> IncrementalIntervalModification::
identifyFinalGoalIntervalAndDelay() const
{
    if (intervals_at_goal.empty())
    {
        return {std::nullopt, -1};
    }
    // original goal interval: the last interval at goal_loc in the original data
    // if goal loc not in original data or no intervals at goal loc, then goal was unreachable
    if (!original_data.entries.contains(original_data.goal_loc))
    {
        return {std::nullopt, -1};
    }
    auto& goal_entry = original_data.entries.at(original_data.goal_loc);
    if (goal_entry.interval_keys.empty())
    {
        return {std::nullopt, -1};
    }
    // goal interval is the one containing (end_t - 1) in original data
    auto original_goal_interval = goal_entry.findIntervalContaining(original_data.max_t - 1);
    if (!original_goal_interval.has_value())
    {
        return {std::nullopt, -1};
    }

    // final goal interval is the last interval at goal_loc in the modified data
    const auto final_goal_key = intervals_at_goal.back();
    // get the interval for the final goal key
    const auto final_goal_interval = getInterval(final_goal_key);
    // if the goal interval does not contain (end_t - 1), then the goal is unreachable
    if (final_goal_interval.end_t <= original_data.max_t - 1)
    {
        return {std::nullopt, -1};
    }
    // delay at goal is the difference between the final goal interval's start_t and the original goal interval's start_t
    int delay_at_goal = final_goal_interval.start_t - original_goal_interval->start_t;
    return {final_goal_key, delay_at_goal};
}

// the keys in frontier may become stale if an interval is delayed
// (because delayed intervals has new start_t and thus new key) in the same round,
// thus we'll need to remap the frontier to the new keys using the result of that round
static std::vector<SIPPIntervalKey> remapFrontier(
    const PartialDelayReasoningResult& last_round_result, std::vector<SIPPIntervalKey> current_frontier)
{
    std::unordered_map<SIPPIntervalKey, SIPPIntervalKey, SIPPIntervalKey::Hash> remap;
    std::unordered_set<SIPPIntervalKey, SIPPIntervalKey::Hash> removed;
    for (const auto& delay_entry : last_round_result.delayed | std::views::values)
    {
        remap.insert({delay_entry.orig, delay_entry.after_delay});
    }
    for (const auto& invalidated_entry : last_round_result.invalidated)
    {
        removed.insert(invalidated_entry);
    }
    std::unordered_set<SIPPIntervalKey, SIPPIntervalKey::Hash> remapped_frontier;
    for (auto& key : current_frontier)
    {
        while (remap.contains(key))
        {
            key = remap.at(key);
        }
        // if key is in removed, then it is invalidated and should be removed from the frontier
        if (removed.contains(key))
        {
            continue;
        }
        remapped_frontier.insert(key);
    }
    return std::vector<SIPPIntervalKey>(remapped_frontier.begin(), remapped_frontier.end());
}

// TODO WIP
// static PartialDelayReasoningResult mergeReasoningResult(PartialDelayReasoningResult base, PartialDelayReasoningResult& added)
// {
//     // merge the results so that the value side of all "delayed" and "split" entries are valid
//     // any delay or split result that's invalid will move the key (original interval) to the invalid list instead;
//     // any split with only one side remaining will become a delay if only the second half remains,
//     // or be removed from result if only first half remains.
//
//     // entries in the invalid list will all exist in original_data and not exist in the output of SIPPData(this)
//
//     // merge the two first
//     for (auto& delay_entry : added.delayed)
//     {
//         base.delayed.insert(delay_entry);
//     }
//     for (auto& invalidated_entry : added.invalidated)
//     {
//         base.invalidated.insert(invalidated_entry);
//     }
//     for (auto& kv : added.split)
//     {
//         base.split.insert(kv);
//     }
//
//
//     // 1. for each delay A->B, if A also exist as the outcome of another delay X->A
//     // then we merge the two into X->B
//     std::unordered_map<SIPPIntervalKey, SIPPIntervalDelay, SIPPIntervalKey::Hash> to_add;
//     std::unordered_set<SIPPIntervalKey, SIPPIntervalKey::Hash> to_remove;
//     for (auto& [orig, delayed] : base.delayed)
//     {
//         // match by the opposite way: if there is another delay that is <delayed, X>,
//         // then the two becomes <orig, X>;
//         // if a merge happened, immediately check if the new <orig, X> can be merged
//         // again with another delay in base.delayed or to_add, until no more merge can be done
//         SIPPIntervalKey cur_after_delay = delayed.after_delay;
//         while (base.delayed.contains(cur_after_delay) || to_add.contains(cur_after_delay))
//         {
//             SIPPIntervalDelay next_delay;
//             if (base.delayed.contains(cur_after_delay))
//             {
//                 next_delay = base.delayed.at(cur_after_delay);
//                 to_remove.insert(cur_after_delay);
//             }
//             else
//             {
//                 next_delay = to_add.at(cur_after_delay);
//                 to_remove.insert(cur_after_delay);
//             }
//             cur_after_delay = next_delay.after_delay;
//             SIPPIntervalDelay new_delay = {
//                 .orig = orig,
//                 .delay = delayed.delay + next_delay.delay,
//                 .after_delay = cur_after_delay
//             };
//             to_add.insert({cur_after_delay, new_delay});
//         }
//     }
//     for (auto& key : to_remove)
//     {
//         base.delayed.erase(key);
//     }
//     for (auto& [key, delay] : to_add)
//     {
//         base.delayed.insert({key, delay});
//     }
//
//     // 2. for each split A->(B,C), if A also exist as the outcome of another delay X->A
//     // then we merge the two into X->(B,C)
//     // in other words, for each delay X->A, if A is split into (B,C), then we remove the delay and the split, and add X->(B,C) instead
//     std::unordered_set<SIPPIntervalKey, SIPPIntervalKey::Hash> to_remove_split;
//     std::unordered_set<SIPPIntervalKey, SIPPIntervalKey::Hash> to_remove_delay;
//     std::unordered_map<SIPPIntervalKey, std::pair<SIPPIntervalKey, SIPPIntervalKey>, SIPPIntervalKey::Hash> to_add_split;
//     for (auto& [orig, delay_result] : base.delayed)
//     {
//         if (base.split.contains(delay_result.after_delay))
//         {
//             auto split_result = base.split.at(delay_result.after_delay);
//             to_remove_split.insert(delay_result.after_delay);
//             to_remove_delay.insert(orig);
//             to_add_split.insert({orig, split_result});
//         }
//     }
//     for (auto& key : to_remove_split)
//     {
//         base.split.erase(key);
//     }
//     for (auto& key : to_remove_delay)
//     {
//         base.delayed.erase(key);
//     }
//     for (auto& [key, split_pair] : to_add_split)
//     {
//         base.split.insert({key, split_pair});
//     }
//
//     // 3. for each delay A->B, if B is invalidated, we move A to the invalid list instead of B
//     std::unordered_set<SIPPIntervalKey, SIPPIntervalKey::Hash> to_remove_delay2;
//     std::unordered_set<SIPPIntervalKey, SIPPIntervalKey::Hash> to_remove_invalidated;
//     std::unordered_set<SIPPIntervalKey, SIPPIntervalKey::Hash> to_add_invalidated;
//     for (auto& [orig, delay_result] : base.delayed)
//     {
//         if (base.invalidated.contains(delay_result.after_delay))
//         {
//             to_remove_delay2.insert(orig);
//             to_remove_invalidated.insert(delay_result.after_delay);
//             to_add_invalidated.insert(orig);
//         }
//     }
//     for (auto& key : to_remove_delay2)
//     {
//         base.delayed.erase(key);
//     }
//     for (auto& key : to_remove_invalidated)
//     {
//         base.invalidated.erase(key);
//     }
//     for (auto& key : to_add_invalidated)
//     {
//         base.invalidated.insert(key);
//     }
//
//     // 4. for each split A->(B,C), if B is invalidated, we replace this with a delay of A->C
//
//     // 5. for each split A->(B,C), if C is invalidated, then we
//     //  either replace this with A->B if B.start_t > A.start_t, or remove this entry if B.start_t == A.start_t
// }

DelayReasoningResult IncrementalIntervalModification::performDelayReasoning(
    const std::vector<UnsafeInterval>& unsafe_intervals, std::vector<UnsafeTransition> unsafe_transitions)
{
    if (delayReasoningPerformed)
    {
        throw std::runtime_error("Error: attempted to reuse incremental modification overlay");
    }
    delayReasoningPerformed = true;

    auto merged_conflicts = this->identifyAffectedIntervals(unsafe_intervals);

    auto affected_children = this->identifyTransitionAffectedIntervals(unsafe_transitions);
    auto [immediate_delays, affected_children2] = this->applyUnsafeIntervals(merged_conflicts);

    // create list for each type of delay and add the initial results
    // delayed map: {after delay interval -> delay), for merging multiple delay on save interval to get the total delay
    std::unordered_map<SIPPIntervalKey, SIPPIntervalDelay, SIPPIntervalKey::Hash> delayed;
    for (auto& delay_entry : immediate_delays.delayed|std::views::values)
    {
        if (delayed.contains(delay_entry.orig))
        {
            auto cur = delayed.at(delay_entry.orig);
            cur.after_delay = delay_entry.after_delay;
            cur.delay = cur.delay + delay_entry.delay;
            delayed.insert({delay_entry.after_delay, cur});
            delayed.erase(delay_entry.orig);
        }
        else
        {
            delayed.insert({delay_entry.after_delay, delay_entry});
        }
    }
    std::unordered_set<SIPPIntervalKey, SIPPIntervalKey::Hash> invalidated;
    invalidated.insert(immediate_delays.invalidated.begin(), immediate_delays.invalidated.end());
    std::unordered_map<SIPPIntervalKey, std::pair<SIPPIntervalKey, SIPPIntervalKey>, SIPPIntervalKey::Hash> split;
    for (auto& kv : immediate_delays.split)
    {
        split.insert(kv);
    }

    affected_children.insert(affected_children.end(), affected_children2.begin(), affected_children2.end());
    affected_children = remapFrontier(immediate_delays, affected_children);

    auto delay_check_result = checkForDelays(affected_children);

    for (auto& delay_entry : delay_check_result.delayed|std::views::values)
    {
        if (delayed.contains(delay_entry.orig))
        {
            auto cur = delayed.at(delay_entry.orig);
            cur.after_delay = delay_entry.after_delay;
            cur.delay = cur.delay + delay_entry.delay;
            delayed.insert({delay_entry.after_delay, cur});
            delayed.erase(delay_entry.orig);
        }
        else
        {
            delayed.insert({delay_entry.after_delay, delay_entry});
        }
    }
    invalidated.insert(delay_check_result.invalidated.begin(), delay_check_result.invalidated.end());
    // affected_children = delay_check_affected_children;
    // remapFrontier(delay_check_result, affected_children);

    /*
     * Not necessary, the delay check via support already identifies all delayed children at once
     *
     * Original logic propagates in waves where each update identifies any interval affected by the further delays,
     * until no more affected children are found. However this method require many rounds to identify cyclic dependencies
     * making it impractical for large max_t.
     *
    while (!affected_children.empty())
    {
        auto [first, second] = this->partialResultByPropagatingChildren(affected_children);
        auto& subsequent_delays = first;
        affected_children = remapFrontier(subsequent_delays, second);

        // merge with existing results
        for (auto& delay_entry : subsequent_delays.delayed | std::views::values)
        {
            if (delayed.contains(delay_entry.orig))
            {
                auto cur = delayed.at(delay_entry.orig);
                cur.after_delay = delay_entry.after_delay;
                cur.delay = cur.delay + delay_entry.delay;
                delayed.insert({delay_entry.after_delay, cur});
                delayed.erase(delay_entry.orig);
            }
            else
            {
                delayed.insert({delay_entry.after_delay, delay_entry});
            }
        }
        invalidated.insert(subsequent_delays.invalidated.begin(), subsequent_delays.invalidated.end());
        for (auto& kv : subsequent_delays.split)
        {
            split.insert(kv);
        }
    }*/


    // convert the data to output format
    std::unordered_map<SIPPIntervalKey, SIPPIntervalDelay, SIPPIntervalKey::Hash> delayed_vec;
    for (auto& delay_entry : delayed | std::views::values)
    {
        delayed_vec.insert({delay_entry.orig, delay_entry});
    }

    // identify the goal and delay at goal
    auto [goal_interval, goal_delay] = this->identifyFinalGoalIntervalAndDelay();

    this->delayReasoningCompleted = true;

    return {
        .delayed = delayed_vec,
        .invalidated = invalidated,
        .split = split,
        .final_goal_interval = goal_interval,
        .delay_at_goal = goal_delay
    };
}
