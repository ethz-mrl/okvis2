/**
 * @file TestDBoWFilter.cpp
 * @brief Checks filterDBoWResults against a straightforward reference implementation.
 */

#include <algorithm>
#include <map>
#include <random>
#include <set>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include <okvis/DBoWFilter.hpp>

namespace {

using Selection = std::vector<std::pair<DBoW2::EntryId, double>>;

Selection referenceFilter(const DBoW2::QueryResults &resultsByScore) {
  std::map<DBoW2::EntryId, double> scoreOfId;
  for (const DBoW2::Result &result : resultsByScore) {
    scoreOfId[result.Id] = result.Score;
  }
  std::set<DBoW2::EntryId> suppressed;
  Selection selected;
  for (const DBoW2::Result &result : resultsByScore) {
    if (result.Score < 0.4) {
      break;
    }
    if (suppressed.count(result.Id)) {
      continue;
    }
    const DBoW2::EntryId begin = result.Id >= 5 ? result.Id - 5 : 0;
    const DBoW2::EntryId end = result.Id + 5;
    bool isMax = true;
    for (auto it = scoreOfId.lower_bound(begin); it != scoreOfId.end() && it->first <= end; ++it) {
      if (it->second > result.Score) {
        isMax = false;
      }
    }
    if (!isMax) {
      continue;
    }
    for (DBoW2::EntryId a = begin; a <= end; ++a) {
      suppressed.insert(a);
    }
    selected.emplace_back(result.Id, result.Score);
  }
  std::sort(selected.begin(), selected.end());
  return selected;
}

void sortByScore(DBoW2::QueryResults &results) {
  std::stable_sort(results.begin(), results.end(),
                   [](const DBoW2::Result &a, const DBoW2::Result &b) { return a.Score > b.Score; });
}

DBoW2::QueryResults randomResults(std::mt19937 &rng, size_t databaseSize, double hitFraction,
                                  int scoreLevels) {
  std::bernoulli_distribution hit(hitFraction);
  std::uniform_int_distribution<int> level(0, scoreLevels);
  DBoW2::QueryResults results;
  for (size_t id = 0; id < databaseSize; ++id) {
    if (hit(rng)) {
      results.push_back(DBoW2::Result(DBoW2::EntryId(id), double(level(rng)) / scoreLevels));
    }
  }
  // Ties in database order would be arbitrary in TemplatedDatabase::query(); shuffle them.
  std::shuffle(results.begin(), results.end(), rng);
  sortByScore(results);
  return results;
}

Selection filter(const Selection &idsAndScores) {
  DBoW2::QueryResults results;
  for (const auto &entry : idsAndScores) {
    results.push_back(DBoW2::Result(entry.first, entry.second));
  }
  sortByScore(results);
  Selection selected;
  okvis::filterDBoWResults(results, selected);
  return selected;
}

}  // namespace

TEST(DBoWFilter, Empty) {
  Selection selected{{1, 1.0}};
  okvis::filterDBoWResults(DBoW2::QueryResults(), selected);
  EXPECT_TRUE(selected.empty());
}

TEST(DBoWFilter, NeighbourhoodIsById) {
  // Only far-apart ids are present: each is its own local maximum, even though they are adjacent
  // in the result list, and each keeps its own score.
  const Selection expected{{10, 0.5}, {30, 0.9}, {50, 0.7}};
  EXPECT_EQ(filter({{10, 0.5}, {30, 0.9}, {50, 0.7}}), expected);
}

TEST(DBoWFilter, IdsAboveResultCountAreKept) {
  const Selection expected{{100, 0.6}, {200, 0.8}};
  EXPECT_EQ(filter({{100, 0.6}, {200, 0.8}}), expected);
}

TEST(DBoWFilter, SuppressionWithinRadius) {
  // 12 suppresses 8 and 17. 18 is outside 12's radius, but the suppressed 17 still outscores it.
  Selection results{{8, 0.6}, {12, 0.9}, {17, 0.5}, {18, 0.45}, {30, 0.3}};
  const Selection expected{{12, 0.9}};
  EXPECT_EQ(filter(results), expected);
  // Without 17 dominating it, 18 is a local maximum.
  results = {{8, 0.6}, {12, 0.9}, {17, 0.4}, {18, 0.45}};
  const Selection expected2{{12, 0.9}, {18, 0.45}};
  EXPECT_EQ(filter(results), expected2);
}

TEST(DBoWFilter, MissingIdsAreIgnored) {
  // Gaps in the ids must not pull in scores of other entries.
  const Selection expected{{3, 0.5}, {9, 0.6}};
  EXPECT_EQ(filter({{3, 0.5}, {9, 0.6}, {20, 0.95}}).size(), 3u);
  EXPECT_EQ(filter({{3, 0.5}, {9, 0.6}}), expected);
}

TEST(DBoWFilter, MatchesReference) {
  std::mt19937 rng(42);
  std::vector<std::pair<DBoW2::EntryId, double>> selected;
  for (int trial = 0; trial < 20000; ++trial) {
    const size_t databaseSize = std::uniform_int_distribution<size_t>(0, 300)(rng);
    const double hitFraction = std::uniform_real_distribution<double>(0.05, 1.0)(rng);
    // Few score levels force many ties; many levels give mostly distinct scores.
    const int scoreLevels = std::uniform_int_distribution<int>(2, 1000)(rng);
    const DBoW2::QueryResults results = randomResults(rng, databaseSize, hitFraction, scoreLevels);
    okvis::filterDBoWResults(results, selected);
    ASSERT_EQ(referenceFilter(results), selected) << "trial " << trial;
  }
}
