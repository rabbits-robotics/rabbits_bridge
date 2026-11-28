// シリアルのボーレート（整数）を termios の speed_t に直す。対応外は 0。
#ifndef RABBITS_BRIDGE__SERIAL_BAUD_HPP_
#define RABBITS_BRIDGE__SERIAL_BAUD_HPP_

#include <termios.h>

namespace rabbits_bridge
{

inline speed_t ToSpeed(int baud)
{
  switch (baud) {
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    case 1000000: return B1000000;
    case 2000000: return B2000000;
    default: return 0;
  }
}

}  // namespace rabbits_bridge

#endif  // RABBITS_BRIDGE__SERIAL_BAUD_HPP_
