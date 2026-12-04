#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace fcs::L2::ldm_detail {

struct PairCandidate {
    size_t first_local_idx{0};
    size_t second_local_idx{0};
    float score{0.0F};
};

struct MatchResult {
    int pair_count{0};
    float score{0.0F};
};

inline bool better_match(const MatchResult& lhs, const MatchResult& rhs) {
    return lhs.pair_count > rhs.pair_count
        || (lhs.pair_count == rhs.pair_count && lhs.score > rhs.score);
}

struct GreedyMatchResult {
    int pair_count{0};
    float score{0.0F};
    std::vector<PairCandidate> selected;
};

constexpr size_t kExactMatchingMaxBlobs = 12;

[[nodiscard]] inline GreedyMatchResult greedy_match_pairs(
    std::vector<PairCandidate> candidates, size_t blob_count);

// 统一的不重叠配对核心：小规模使用状态压缩 DP，大规模使用确定性贪心。
// 返回输入 candidates 的索引，便于调用方保留自己的附加几何指标。
[[nodiscard]] inline std::vector<size_t> select_pair_indices(
    const std::vector<PairCandidate>& candidates, size_t blob_count) {
    if (candidates.empty() || blob_count == 0) {
        return {};
    }

    std::vector<std::vector<size_t>> adjacency(blob_count);
    for (size_t i = 0; i < candidates.size(); ++i) {
        const auto& c = candidates[i];
        if (c.first_local_idx >= blob_count || c.second_local_idx >= blob_count
            || c.first_local_idx == c.second_local_idx) {
            continue;
        }
        adjacency[c.first_local_idx].push_back(i);
        adjacency[c.second_local_idx].push_back(i);
    }

    if (blob_count > kExactMatchingMaxBlobs) {
        auto greedy = greedy_match_pairs(candidates, blob_count);
        std::vector<size_t> indices;
        indices.reserve(greedy.selected.size());
        for (const auto& selected : greedy.selected) {
            const auto it = std::find_if(candidates.begin(), candidates.end(), [&](const auto& c) {
                return c.first_local_idx == selected.first_local_idx
                    && c.second_local_idx == selected.second_local_idx;
            });
            if (it != candidates.end()) {
                indices.push_back(static_cast<size_t>(it - candidates.begin()));
            }
        }
        return indices;
    }

    const uint64_t full_mask = (uint64_t{1} << blob_count) - 1u;
    std::vector<bool> cached(static_cast<size_t>(full_mask + 1u), false);
    std::vector<MatchResult> best(static_cast<size_t>(full_mask + 1u));
    std::vector<int> best_choice(static_cast<size_t>(full_mask + 1u), -2);

    const auto solve = [&](auto&& self, uint64_t used_mask) -> MatchResult {
        if (used_mask == full_mask) {
            return {};
        }
        const auto mask_index = static_cast<size_t>(used_mask);
        if (cached[mask_index]) {
            return best[mask_index];
        }

        size_t first_unused = 0;
        while ((used_mask & (uint64_t{1} << first_unused)) != 0u) {
            ++first_unused;
        }

        MatchResult best_result = self(self, used_mask | (uint64_t{1} << first_unused));
        int choice = -1;
        for (const size_t candidate_idx : adjacency[first_unused]) {
            const auto& candidate = candidates[candidate_idx];
            const size_t other_idx = candidate.first_local_idx == first_unused
                                   ? candidate.second_local_idx
                                   : candidate.first_local_idx;
            const uint64_t other_bit = uint64_t{1} << other_idx;
            if ((used_mask & other_bit) != 0u) {
                continue;
            }
            auto candidate_result =
                self(self, used_mask | (uint64_t{1} << first_unused) | other_bit);
            ++candidate_result.pair_count;
            candidate_result.score += candidate.score;
            if (better_match(candidate_result, best_result)) {
                best_result = candidate_result;
                choice = static_cast<int>(candidate_idx);
            }
        }

        cached[mask_index] = true;
        best[mask_index] = best_result;
        best_choice[mask_index] = choice;
        return best_result;
    };
    static_cast<void>(solve(solve, 0u));

    std::vector<size_t> selected_indices;
    uint64_t used_mask = 0u;
    while (used_mask != full_mask) {
        size_t first_unused = 0;
        while ((used_mask & (uint64_t{1} << first_unused)) != 0u) {
            ++first_unused;
        }
        const int candidate_idx = best_choice[static_cast<size_t>(used_mask)];
        if (candidate_idx < 0) {
            used_mask |= uint64_t{1} << first_unused;
            continue;
        }

        const auto& candidate = candidates[static_cast<size_t>(candidate_idx)];
        selected_indices.push_back(static_cast<size_t>(candidate_idx));
        const size_t other_idx = candidate.first_local_idx == first_unused
                               ? candidate.second_local_idx
                               : candidate.first_local_idx;
        used_mask |= (uint64_t{1} << first_unused) | (uint64_t{1} << other_idx);
    }
    return selected_indices;
}

// 大聚类的有界兜底：按分数确定性贪心，保证一个光斑最多参与一对。
[[nodiscard]] inline GreedyMatchResult greedy_match_pairs(
    std::vector<PairCandidate> candidates, size_t blob_count) {
    std::sort(candidates.begin(), candidates.end(), [](const auto& lhs, const auto& rhs) {
        if (lhs.score != rhs.score) {
            return lhs.score > rhs.score;
        }
        if (lhs.first_local_idx != rhs.first_local_idx) {
            return lhs.first_local_idx < rhs.first_local_idx;
        }
        return lhs.second_local_idx < rhs.second_local_idx;
    });

    std::vector<bool> used(blob_count, false);
    GreedyMatchResult result;
    for (const auto& candidate : candidates) {
        if (candidate.first_local_idx >= blob_count
            || candidate.second_local_idx >= blob_count
            || used[candidate.first_local_idx] || used[candidate.second_local_idx]) {
            continue;
        }
        used[candidate.first_local_idx]  = true;
        used[candidate.second_local_idx] = true;
        ++result.pair_count;
        result.score += candidate.score;
        result.selected.push_back(candidate);
    }
    return result;
}

}  // namespace fcs::L2::ldm_detail
