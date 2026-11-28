// transceiver_module_bridge: ゲームモジュール（トランシーバーモジュール）の UART フレームを受けて配信する。
//   パラメータ: device（既定 /dev/ttyUSB0。gamma の Pi 5 は GPIO14/15 の /dev/ttyAMA0）、baud（既定 115200）
//   出力: game_data_input (rabbits_msgs/GameDataInput。キー・マウス。途絶で全部離した扱いに戻す),
//         game_data_robot (rabbits_msgs/GameDataRobot。HP・熱量)
#ifndef RABBITS_BRIDGE__TRANSCEIVER_MODULE_BRIDGE_NODE_HPP_
#define RABBITS_BRIDGE__TRANSCEIVER_MODULE_BRIDGE_NODE_HPP_

#include <cstdint>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include <rabbits_msgs/msg/game_data_input.hpp>
#include <rabbits_msgs/msg/game_data_robot.hpp>

class TransceiverModuleBridge : public rclcpp::Node
{
public:
  static constexpr int BUFFER_SIZE = 1500;
  static constexpr double CB_RATE = 100.0;  // Hz
  static constexpr double CONTROL_LOST_TIMEOUT = 0.5;  // s

  explicit TransceiverModuleBridge(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~TransceiverModuleBridge();

  static uint8_t CalculateCRC8(const uint8_t * data, size_t length);
  static uint16_t CalculateCRC16(const uint8_t * data, size_t length);
  static void ProcessFrameData(
    uint8_t command_type, uint8_t * data, uint16_t data_length,
    rabbits_msgs::msg::GameDataInput & game_data_input,
    rabbits_msgs::msg::GameDataRobot & game_data_robot,
    int & control_lost_counter);
  static void ProcessBuffer(
    uint8_t * buffer, int & buffer_index,
    rabbits_msgs::msg::GameDataInput & game_data_input,
    rabbits_msgs::msg::GameDataRobot & game_data_robot,
    int & control_lost_counter,
    bool & input_updated, bool & robot_updated);

private:
  int OpenSerialPort(const std::string & device, int baud);
  void TimerCB();
  static void DropOneByte(uint8_t * buffer, int & buffer_index);

  int fd1_ = -1;

  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<rabbits_msgs::msg::GameDataInput>::SharedPtr game_data_input_pub_;
  rclcpp::Publisher<rabbits_msgs::msg::GameDataRobot>::SharedPtr game_data_robot_pub_;

  uint8_t buffer_[BUFFER_SIZE];
  int buffer_index_;
  int control_lost_counter_;

  rabbits_msgs::msg::GameDataInput game_data_input_;
  rabbits_msgs::msg::GameDataRobot game_data_robot_;
};

#endif  // RABBITS_BRIDGE__TRANSCEIVER_MODULE_BRIDGE_NODE_HPP_
