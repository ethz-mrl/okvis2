/**
 * @file DBoWFilter.hpp
 * @brief Non-maximum suppression of DBoW query results for place recognition.
 */

#ifndef INCLUDE_OKVIS_DBOWFILTER_HPP_
#define INCLUDE_OKVIS_DBOWFILTER_HPP_

#include <algorithm>
#include <utility>
#include <vector>

#include <DBoW2/QueryResults.h>

namespace okvis {

/**
 * @brief Select DBoW results that are local score maxima among nearby database entries.
 *
 * Reproduces Frontend's original std::set based filter exactly, including its quirks: the
 * neighbourhood of an entry and the reported score are looked up by *position* in the
 * id-sorted results (not by entry id), entries whose id is not below the number of results are
 * skipped, and the suppression check uses the score-order index.
 *
 * @param[in] resultsByScore Output of TemplatedDatabase::query(), best score first.
 * @param[out] selected Selected entry ids in ascending order, each with the score found at that
 *                      position of the id-sorted results.
 */
inline void filterDBoWResults(const DBoW2::QueryResults &resultsByScore,
                              std::vector<std::pair<DBoW2::EntryId, double>> &selected) {
  constexpr int nonmaxRadius = 5;
  constexpr double minScore = 0.4;

  selected.clear();
  const size_t numResults = resultsByScore.size();
  if (numResults == 0) {
    return;
  }

  // Scores in ascending id order. Ids are unique, so bucketing by id gives the same order as
  // sorting by id.
  DBoW2::EntryId maxId = 0;
  for (const DBoW2::Result &result : resultsByScore) {
    maxId = std::max(maxId, result.Id);
  }
  std::vector<char> hasId(size_t(maxId) + 1, 0);
  std::vector<double> scoreOfId(size_t(maxId) + 1);
  for (const DBoW2::Result &result : resultsByScore) {
    hasId[result.Id] = 1;
    scoreOfId[result.Id] = result.Score;
  }
  std::vector<double> scoreAtPosition;
  scoreAtPosition.reserve(numResults);
  for (size_t id = 0; id <= maxId; ++id) {
    if (hasId[id]) {
      scoreAtPosition.push_back(scoreOfId[id]);
    }
  }

  std::vector<char> suppressed(numResults, 0);
  for (size_t f = 0; f < numResults; ++f) {
    const double score = resultsByScore[f].Score;
    const DBoW2::EntryId id = resultsByScore[f].Id;
    if (id >= numResults) {
      continue;
    }
    if (score < minScore) {
      break;
    }
    if (suppressed[f]) {
      continue;
    }
    const int begin = std::max(0, int(id) - nonmaxRadius);
    const int end = std::min(int(numResults - 1), int(id) + nonmaxRadius);
    bool isMax = true;
    for (int a = begin; a <= end; ++a) {
      if (scoreAtPosition[a] > score) {
        isMax = false;
      }
    }
    if (!isMax) {
      continue;
    }
    for (int a = begin; a <= end; ++a) {
      suppressed[a] = 1;
    }
    selected.emplace_back(id, 0.0);
  }

  std::sort(selected.begin(), selected.end());
  for (auto &entry : selected) {
    entry.second = scoreAtPosition[entry.first];
  }
}

}  // namespace okvis

#endif  // INCLUDE_OKVIS_DBOWFILTER_HPP_
