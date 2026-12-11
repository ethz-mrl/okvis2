/**
 * @file TestHammingMatching.cpp
 * @brief Checks findClosestDescriptor48 against brisk's Hamming distance loop.
 */

#include <cstdint>
#include <random>
#include <vector>

#include <gtest/gtest.h>

#include <brisk/internal/hamming.h>
#include <okvis/HammingMatching.hpp>

TEST(HammingMatching, MatchesBriskLoop) {
  std::mt19937 rng(7);
  std::uniform_int_distribution<int> byte(0, 255);
  std::uniform_int_distribution<int> bit(0, 48 * 8 - 1);
  for (int trial = 0; trial < 2000; ++trial) {
    const size_t K = std::uniform_int_distribution<size_t>(0, 300)(rng);
    std::vector<unsigned char> query(48);
    for (auto &b : query) {
      b = static_cast<unsigned char>(byte(rng));
    }
    // Descriptors near the query (few flipped bits) give many equal distances.
    std::vector<unsigned char> descriptors(48 * K + 1);
    const int maxFlips = std::uniform_int_distribution<int>(0, 200)(rng);
    for (size_t k = 0; k < K; ++k) {
      for (size_t i = 0; i < 48; ++i) {
        descriptors[48 * k + i] = query[i];
      }
      const int flips = std::uniform_int_distribution<int>(0, maxFlips)(rng);
      for (int f = 0; f < flips; ++f) {
        const int b = bit(rng);
        descriptors[48 * k + b / 8] ^= static_cast<unsigned char>(1 << (b % 8));
      }
    }
    const uint32_t threshold = std::uniform_int_distribution<uint32_t>(0, 400)(rng);

    uint32_t expectedDist = threshold;
    size_t expectedK = 12345;
    for (size_t k = 0; k < K; ++k) {
      const uint32_t dist = brisk::Hamming::PopcntofXORed(descriptors.data() + 48 * k,
                                                          query.data(), 3);
      if (dist < expectedDist) {
        expectedDist = dist;
        expectedK = k;
      }
    }

    uint32_t dist = threshold;
    size_t kMin = 12345;
    okvis::findClosestDescriptor48(query.data(), descriptors.data(), K, dist, kMin);
    ASSERT_EQ(expectedDist, dist) << "trial " << trial;
    ASSERT_EQ(expectedK, kMin) << "trial " << trial;
  }
}
