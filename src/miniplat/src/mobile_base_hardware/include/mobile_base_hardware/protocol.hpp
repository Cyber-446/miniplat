#ifndef MOBILE_BASE_HARDWARE__PROTOCOL_HPP_
#define MOBILE_BASE_HARDWARE__PROTOCOL_HPP_

#include <array>
#include <cstdint>
#include <cstring>

namespace mobile_base_hardware
{

#pragma pack(push, 1)
struct WheelCommandPacket
{
  char mode;
  double command[4];
};

struct WheelStatePacket
{
  char symbol;
  float velocity_feedback[4];
};
#pragma pack(pop)

static_assert(sizeof(WheelCommandPacket) == 33, "WheelCommandPacket must be 33 bytes");
static_assert(sizeof(WheelStatePacket) == 17, "WheelStatePacket must be 17 bytes");

inline WheelCommandPacket make_packet(
  char mode, const std::array<double, 4> & wheel_commands_rpm)
{
  WheelCommandPacket packet{};
  packet.mode = mode;
  std::memcpy(packet.command, wheel_commands_rpm.data(), sizeof(packet.command));
  return packet;
}

inline bool is_state_packet(const WheelStatePacket & packet)
{
  return packet.symbol == 's';
}

}  // namespace mobile_base_hardware

#endif  // MOBILE_BASE_HARDWARE__PROTOCOL_HPP_
