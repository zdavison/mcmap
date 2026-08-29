#include "../src/helper.h"
#include <gtest/gtest.h>

TEST(TestIsDecimal, AcceptsWholeNumbers) {
  EXPECT_TRUE(isDecimal("135"));
  EXPECT_TRUE(isDecimal("0"));
}

TEST(TestIsDecimal, AcceptsFractions) {
  EXPECT_TRUE(isDecimal("25.5"));
  EXPECT_TRUE(isDecimal("0.125"));
}

TEST(TestIsDecimal, AcceptsALeadingMinusSign) {
  EXPECT_TRUE(isDecimal("-10.5"));
  EXPECT_TRUE(isDecimal("-90"));
}

TEST(TestIsDecimal, RejectsTextAndEmptyInput) {
  EXPECT_FALSE(isDecimal("abc"));
  EXPECT_FALSE(isDecimal(""));
  EXPECT_FALSE(isDecimal("-"));
}

TEST(TestIsDecimal, RejectsMoreThanOnePoint) {
  EXPECT_FALSE(isDecimal("1.2.3"));
  EXPECT_FALSE(isDecimal("."));
}
