#include <gtest/gtest.h>

#include "rabbits_bridge/serial_baud.hpp"

TEST(SerialBaudTest, MapsSupportedRates)
{
  EXPECT_EQ(rabbits_bridge::ToSpeed(115200), B115200);
  EXPECT_EQ(rabbits_bridge::ToSpeed(230400), B230400);
  EXPECT_EQ(rabbits_bridge::ToSpeed(2000000), B2000000);
}

TEST(SerialBaudTest, UnsupportedRateIsZero)
{
  EXPECT_EQ(rabbits_bridge::ToSpeed(9600), 0u);
  EXPECT_EQ(rabbits_bridge::ToSpeed(0), 0u);
}
