#include <gtest/gtest.h>
#include <fcntl.h>
#include <stdlib.h>
#include <unistd.h>

#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <rabbits_msgs/msg/game_data_robot.hpp>

#include "rabbits_bridge/transceiver_module_bridge_node.hpp"

// 擬似端末（pty）でシリアルを置き換える。スレーブ側のパスを device パラメータに渡し、
// マスター側からトランシーバーモジュールのフレームを書く。
class TransceiverBridgeTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    master_ = posix_openpt(O_RDWR | O_NOCTTY);
    ASSERT_GE(master_, 0);
    ASSERT_EQ(grantpt(master_), 0);
    ASSERT_EQ(unlockpt(master_), 0);
    slave_path_ = ptsname(master_);
  }

  void TearDown() override
  {
    close(master_);
    rclcpp::shutdown();
  }

  std::shared_ptr<TransceiverModuleBridge> Make(const std::string & device, int baud)
  {
    auto options = rclcpp::NodeOptions().parameter_overrides({
      rclcpp::Parameter("device", device),
      rclcpp::Parameter("baud", baud),
    });
    return std::make_shared<TransceiverModuleBridge>(options);
  }

  int master_ = -1;
  std::string slave_path_;
};

TEST_F(TransceiverBridgeTest, OpensDeviceFromParameter)
{
  auto node = Make(slave_path_, 115200);
  EXPECT_TRUE(rclcpp::ok());
  EXPECT_EQ(node->get_parameter("device").as_string(), slave_path_);
  EXPECT_EQ(node->get_parameter("baud").as_int(), 115200);
}

TEST_F(TransceiverBridgeTest, ShutsDownWhenDeviceMissing)
{
  auto node = Make("/dev/rabbits_bridge_does_not_exist", 115200);
  EXPECT_FALSE(rclcpp::ok());
}

TEST_F(TransceiverBridgeTest, ShutsDownOnUnsupportedBaud)
{
  auto node = Make(slave_path_, 12345);
  EXPECT_FALSE(rclcpp::ok());
}

TEST_F(TransceiverBridgeTest, PublishesRobotDataReadFromDevice)
{
  auto node = Make(slave_path_, 115200);
  ASSERT_TRUE(rclcpp::ok());
  rabbits_msgs::msg::GameDataRobot::SharedPtr got;
  auto sub = node->create_subscription<rabbits_msgs::msg::GameDataRobot>(
    "game_data_robot", 10,
    [&got](rabbits_msgs::msg::GameDataRobot::SharedPtr msg) {got = msg;});

  // 2026-11-29 に gamma の Pi（GPIO UART）で実際に受けた DataRobot フレーム:
  // type 0 / team 0 / 弾速上限 30 / HP 200 / 200 / 熱量 0 / 90
  const uint8_t frame[] = {
    0xAE, 0x01, 0x0B, 0x00, 0xC7,
    0x00, 0x00, 0x1E, 0xC8, 0x00, 0xC8, 0x00, 0x5A, 0x00, 0x00, 0x00,
    0x2F, 0xD9,
  };
  ASSERT_EQ(write(master_, frame, sizeof(frame)), static_cast<ssize_t>(sizeof(frame)));

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
  while (!got && std::chrono::steady_clock::now() < deadline) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_TRUE(got);
  EXPECT_EQ(got->projectile_speed_max, 30);
  EXPECT_EQ(got->max_hp, 200);
  EXPECT_EQ(got->current_hp, 200);
  EXPECT_EQ(got->max_heat, 90);
  EXPECT_EQ(got->current_heat, 0);
}

// ペイロードに端末の特殊文字（^C 0x03、^Z 0x1A）が入っていても落とさない。
// ISIG が残っていると tty の行規範がこのバイトを食って入力バッファも捨てる。
TEST_F(TransceiverBridgeTest, PassesTerminalControlBytesInPayload)
{
  auto node = Make(slave_path_, 115200);
  ASSERT_TRUE(rclcpp::ok());
  rabbits_msgs::msg::GameDataInput::SharedPtr got;
  auto sub = node->create_subscription<rabbits_msgs::msg::GameDataInput>(
    "game_data_input", 10,
    [&got](rabbits_msgs::msg::GameDataInput::SharedPtr msg) {got = msg;});

  // DataInput: mouse_delta_x = 3 (0x0003), mouse_delta_y = 26 (0x001A)
  uint8_t frame[7 + 9] = {0xAE, 0x00, 0x09, 0x00, 0x00,
    0x03, 0x00, 0x1A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
  frame[4] = TransceiverModuleBridge::CalculateCRC8(frame, 4);
  const uint16_t crc16 = TransceiverModuleBridge::CalculateCRC16(frame, 14);
  frame[14] = crc16 & 0xFF;
  frame[15] = crc16 >> 8;
  ASSERT_EQ(write(master_, frame, sizeof(frame)), static_cast<ssize_t>(sizeof(frame)));

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(300);
  while (!got && std::chrono::steady_clock::now() < deadline) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_TRUE(got);
  EXPECT_EQ(got->mouse_delta_x, 3);
  EXPECT_EQ(got->mouse_delta_y, 26);
}
