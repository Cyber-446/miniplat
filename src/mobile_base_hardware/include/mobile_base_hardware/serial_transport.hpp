#ifndef MOBILE_BASE_HARDWARE__SERIAL_TRANSPORT_HPP_
#define MOBILE_BASE_HARDWARE__SERIAL_TRANSPORT_HPP_

#include <cstddef>
#include <cstdint>
#include <sys/types.h>
#include <string>

namespace mobile_base_hardware
{

class SerialTransport
{
public:
  SerialTransport() = default;
  ~SerialTransport();

  bool open_port(const std::string & device, int baud_rate);
  void close_port();
  bool is_open() const;
  bool write_bytes(const uint8_t * data, std::size_t size);
  ssize_t read_bytes(uint8_t * data, std::size_t size);

private:
  int get_baud_constant(int baud_rate) const;

  int fd_{-1};
};

}  // namespace mobile_base_hardware

#endif  // MOBILE_BASE_HARDWARE__SERIAL_TRANSPORT_HPP_
