#include "mobile_base_hardware/serial_transport.hpp"

#include <cerrno>
#include <cstring>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

namespace mobile_base_hardware
{

SerialTransport::~SerialTransport()
{
  close_port();
}

bool SerialTransport::open_port(const std::string & device, int baud_rate)
{
  close_port();

  fd_ = open(device.c_str(), O_RDWR | O_NOCTTY | O_SYNC | O_NONBLOCK);
  if (fd_ < 0) {
    return false;
  }

  termios tty {};
  if (tcgetattr(fd_, &tty) != 0) {
    close_port();
    return false;
  }

  const int baud_constant = get_baud_constant(baud_rate);
  if (baud_constant < 0) {
    close_port();
    return false;
  }

  cfsetospeed(&tty, baud_constant);
  cfsetispeed(&tty, baud_constant);

  tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
  tty.c_iflag &= ~IGNBRK;
  tty.c_lflag = 0;
  tty.c_oflag = 0;
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;

  tty.c_iflag &= ~(IXON | IXOFF | IXANY);
  tty.c_cflag |= (CLOCAL | CREAD);
  tty.c_cflag &= ~(PARENB | PARODD);
  tty.c_cflag &= ~CSTOPB;
  tty.c_cflag &= ~CRTSCTS;

  if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
    close_port();
    return false;
  }

  tcflush(fd_, TCIOFLUSH);
  return true;
}

void SerialTransport::close_port()
{
  if (fd_ >= 0) {
    close(fd_);
    fd_ = -1;
  }
}

bool SerialTransport::is_open() const
{
  return fd_ >= 0;
}

bool SerialTransport::write_bytes(const uint8_t * data, std::size_t size)
{
  if (fd_ < 0) {
    return false;
  }

  const auto bytes_to_write = static_cast<ssize_t>(size);
  const ssize_t written = write(fd_, data, bytes_to_write);
  return written == bytes_to_write;
}

ssize_t SerialTransport::read_bytes(uint8_t * data, std::size_t size)
{
  if (fd_ < 0) {
    return -1;
  }

  const ssize_t bytes_read = read(fd_, data, size);
  if (bytes_read < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
    return 0;
  }

  return bytes_read;
}

int SerialTransport::get_baud_constant(int baud_rate) const
{
  switch (baud_rate) {
    case 9600:
      return B9600;
    case 19200:
      return B19200;
    case 38400:
      return B38400;
    case 57600:
      return B57600;
    case 115200:
      return B115200;
    case 230400:
      return B230400;
    default:
      return -1;
  }
}

}  // namespace mobile_base_hardware
