/**
 * @file TestDBoWFilter.cpp
 * @brief Checks filterDBoWResults against the original Frontend implementation.
 */

#include <algorithm>
#include <cstdint>
#include <numeric>
#include <random>
#include <set>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include <okvis/DBoWFilter.hpp>

namespace {

// Frontend::getFilteredDBoWResult before the rewrite, minus the pose id lookup.
std::vector<std::pair<DBoW2::EntryId, double>> originalFilter(
    const DBoW2::QueryResults &resultsByScore) {
  DBoW2::QueryResults dBoWResult = resultsByScore;
  const DBoW2::QueryResults &dBoWResultOrig = resultsByScore;
  std::sort(dBoWResult.begin(),
            dBoWResult.end(),
            [](const DBoW2::Result &lhs, const DBoW2::Result &rhs) { return lhs.Id < rhs.Id; });

  std::set<uint64_t> ids;
  std::set<uint64_t> suppressedIds;
  const size_t numKeyframes = dBoWResultOrig.size();
  int nonmaxRadius = 5;
  for (size_t f = 0; f < numKeyframes; ++f) {
    const double score = dBoWResultOrig[f].Score;
    const uint64_t id = dBoWResultOrig[f].Id;
    if (id >= dBoWResult.size())
      continue;
    if (score < 0.4) {
      break;
    }
    if (suppressedIds.count(f)) {
      continue;
    }
    bool isMax = true;
    for (int a = std::max(0, int(id) - nonmaxRadius);
         a <= (std::min(int(numKeyframes-1), int(id) + nonmaxRadius));
         ++a) {
      if (dBoWResult[a].Score > score) {
        isMax = false;
      }
    }
    if (!isMax) {
      continue;
    }
    for (int a = std::max(0, int(id) - nonmaxRadius);
         a <= (std::min(int(numKeyframes-1), int(id) + nonmaxRadius));
         ++a) {
      suppressedIds.insert(a);
    }
    ids.insert(id);
  }

  std::vector<std::pair<DBoW2::EntryId, double>> selected;
  for (size_t id : ids) {
    selected.emplace_back(DBoW2::EntryId(id), dBoWResult.at(id).Score);
  }
  return selected;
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
  // Best score first, like TemplatedDatabase::query().
  std::sort(results.begin(), results.end(),
            [](const DBoW2::Result &a, const DBoW2::Result &b) { return a.Score > b.Score; });
  return results;
}

}  // namespace

TEST(DBoWFilter, Empty) {
  std::vector<std::pair<DBoW2::EntryId, double>> selected{{1, 1.0}};
  okvis::filterDBoWResults(DBoW2::QueryResults(), selected);
  EXPECT_TRUE(selected.empty());
}

TEST(DBoWFilter, MatchesOriginal) {
  std::mt19937 rng(42);
  std::vector<std::pair<DBoW2::EntryId, double>> selected;
  for (int trial = 0; trial < 20000; ++trial) {
    const size_t databaseSize = std::uniform_int_distribution<size_t>(0, 300)(rng);
    const double hitFraction = std::uniform_real_distribution<double>(0.05, 1.0)(rng);
    // Few score levels force many ties; many levels give mostly distinct scores.
    const int scoreLevels = std::uniform_int_distribution<int>(2, 1000)(rng);
    DBoW2::QueryResults results = randomResults(rng, databaseSize, hitFraction, scoreLevels);
    if (trial % 2 == 1) {
      // Both must agree on any input order, not only best-score-first.
      std::shuffle(results.begin(), results.end(), rng);
    }
    okvis::filterDBoWResults(results, selected);
    ASSERT_EQ(originalFilter(results), selected) << "trial " << trial;
  }
}
