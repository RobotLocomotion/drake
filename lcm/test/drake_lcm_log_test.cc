#include "drake/lcm/drake_lcm_log.h"

#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "drake/lcmt_drake_signal.hpp"

namespace drake {
namespace lcm {
namespace {

// Generates a log file using the write-only interface, then plays it back
// and check message content with a subscriber.
GTEST_TEST(LcmLogTest, LcmLogTestSaveAndRead) {
  EXPECT_TRUE(DrakeLcmLog::available());

  auto w_log = std::make_unique<DrakeLcmLog>("test.log", true);
  const std::string channel_name("test_channel");

  lcmt_drake_signal message{};
  message.dim = 1;
  message.val.push_back(0.1);
  message.coord.push_back("test");
  message.timestamp = 1234;

  const double log_time = 111;
  Publish(w_log.get(), channel_name, message, log_time);
  // Finish writing.
  w_log.reset();

  auto r_log = std::make_unique<DrakeLcmLog>("test.log", false);

  // Add multiple subscribers to the same channel.
  std::vector<lcmt_drake_signal> messages(3, lcmt_drake_signal{});
  for (int i = 0; i < 3; i++) {
    Subscribe(r_log.get(), channel_name,
              std::function{[i, &messages](const lcmt_drake_signal& x) {
                messages[i] = x;
              }});
  }

  // Also subscribe via SubscribeAllChannels
  bool multichannel_received = false;
  r_log->SubscribeAllChannels(
      [&multichannel_received](std::string_view channel, const void*, int) {
        EXPECT_EQ(channel, "test_channel");
        EXPECT_FALSE(multichannel_received);
        multichannel_received = true;
      });

  double r_time = r_log->GetNextMessageTime();
  EXPECT_NEAR(r_time, log_time, 1e-12);
  r_log->DispatchMessageAndAdvanceLog(r_time);

  for (int i = 0; i < 3; i++) {
    const auto& decoded_message = messages[i];
    EXPECT_EQ(message.dim, decoded_message.dim);
    EXPECT_EQ(message.val.size(), decoded_message.val.size());
    EXPECT_EQ(message.val[0], decoded_message.val[0]);
    EXPECT_EQ(message.coord.size(), decoded_message.coord.size());
    EXPECT_EQ(message.coord[0], decoded_message.coord[0]);
    EXPECT_EQ(message.timestamp, decoded_message.timestamp);
  }

  EXPECT_TRUE(multichannel_received);
}

}  // namespace
}  // namespace lcm
}  // namespace drake
