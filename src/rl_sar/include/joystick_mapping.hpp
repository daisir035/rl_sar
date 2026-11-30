#pragma once

#include <linux/joystick.h>
#include <sys/ioctl.h>
#include <array>
#include <cstring>

// Resolve semantic controls without assuming a USB or Bluetooth enumeration.
inline int GamepadAxisIndex(int fd, unsigned int code)
{
  unsigned char count = 0;
  unsigned char mapping[ABS_CNT] = {};
  if (ioctl(fd, JSIOCGAXES, &count) < 0 || ioctl(fd, JSIOCGAXMAP, mapping) < 0)
    return -1;
  for (int i = 0; i < count && i < ABS_CNT; ++i)
    if (mapping[i] == code) return i;
  return -1;
}

inline int GamepadButtonIndex(int fd, unsigned int code)
{
  unsigned char count = 0;
  unsigned short mapping[KEY_MAX - BTN_MISC + 1] = {};
  if (ioctl(fd, JSIOCGBUTTONS, &count) < 0 || ioctl(fd, JSIOCGBTNMAP, mapping) < 0)
    return -1;
  for (int i = 0; i < count; ++i)
    if (mapping[i] == code) return i;
  return -1;
}

struct GamepadMapping
{
    std::array<int, 8> axes;
    std::array<int, 11> buttons;
};

inline GamepadMapping ReadGamepadMapping(int fd)
{
    unsigned int axes[] = {ABS_X, ABS_Y, ABS_RX, ABS_RY, ABS_Z, ABS_RZ, ABS_HAT0X, ABS_HAT0Y};
    unsigned int buttons[] = {BTN_SOUTH, BTN_EAST, BTN_WEST, BTN_NORTH, BTN_TL, BTN_TR,
        BTN_SELECT, BTN_START, BTN_MODE, BTN_THUMBL, BTN_THUMBR};
    char name[128] = {};
    // Generic HID exposes the Bluetooth Xbox's X/Y and right stick under different codes.
    if (ioctl(fd, JSIOCGNAME(sizeof(name)), name) >= 0 &&
        std::strcmp(name, "Xbox Wireless Controller") == 0 &&
        GamepadAxisIndex(fd, ABS_RX) < 0 && GamepadAxisIndex(fd, ABS_Z) == 2 &&
        GamepadAxisIndex(fd, ABS_RZ) == 3 && GamepadButtonIndex(fd, BTN_NORTH) == 3 &&
        GamepadButtonIndex(fd, BTN_WEST) == 4)
    {
        axes[2] = ABS_Z;
        axes[3] = ABS_RZ;
        axes[4] = ABS_GAS;
        axes[5] = ABS_BRAKE;
        buttons[2] = BTN_NORTH;
        buttons[3] = BTN_WEST;
    }
    GamepadMapping mapping;
    for (size_t i = 0; i < mapping.axes.size(); ++i)
        mapping.axes[i] = GamepadAxisIndex(fd, axes[i]);
    for (size_t i = 0; i < mapping.buttons.size(); ++i)
        mapping.buttons[i] = GamepadButtonIndex(fd, buttons[i]);
    return mapping;
}
