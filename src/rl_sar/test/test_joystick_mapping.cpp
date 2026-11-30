#include "joystick_mapping.hpp"
#include <linux/joystick.h>
#include <algorithm>
#include <array>
#include <cstdarg>
#include <stdexcept>
#include <iostream>
#include <vector>
#include <cstring>

static std::array<unsigned char, 8> axes;
static std::vector<unsigned short> buttons;

// Substitute driver metadata only; exercise the production ioctl lookup.
extern "C" int __wrap_ioctl(int, unsigned long request, ...)
{
    va_list args;
    va_start(args, request);
    void* result = va_arg(args, void*);
    va_end(args);
    if (request == JSIOCGAXES) *static_cast<unsigned char*>(result) = axes.size();
    else if (request == JSIOCGBUTTONS) *static_cast<unsigned char*>(result) = buttons.size();
    else if (request == JSIOCGAXMAP) std::copy(axes.begin(), axes.end(), static_cast<unsigned char*>(result));
    else if (request == JSIOCGBTNMAP) std::copy(buttons.begin(), buttons.end(), static_cast<unsigned short*>(result));
    else if (request == JSIOCGNAME(128)) std::strcpy(static_cast<char*>(result), "Xbox Wireless Controller");
    else return -1;
    return 0;
}

int main()
{
    axes = {ABS_X, ABS_Y, ABS_Z, ABS_RX, ABS_RY, ABS_RZ, ABS_HAT0X, ABS_HAT0Y};
    buttons = {BTN_SOUTH, BTN_EAST, BTN_WEST, BTN_NORTH, BTN_TL, BTN_TR,
               BTN_SELECT, BTN_START, BTN_MODE, BTN_THUMBL, BTN_THUMBR};
    if (GamepadAxisIndex(-1, ABS_RX) != 3 || GamepadButtonIndex(-1, BTN_WEST) != 2)
        throw std::runtime_error("USB Xbox mapping failed");
    const auto usb = ReadGamepadMapping(-1);
    if (usb.axes[2] != 3 || usb.buttons[2] != 2 || usb.buttons[3] != 3)
        throw std::runtime_error("Standard USB mapping was changed");
    axes = {ABS_X, ABS_Y, ABS_RX, ABS_RY, ABS_Z, ABS_RZ, ABS_HAT0X, ABS_HAT0Y};
    std::swap(buttons[2], buttons[3]);
    if (GamepadAxisIndex(-1, ABS_RX) != 2 || GamepadButtonIndex(-1, BTN_WEST) != 3)
        throw std::runtime_error("Alternate Xbox mapping failed");
    if (GamepadAxisIndex(-1, ABS_THROTTLE) != -1 || GamepadButtonIndex(-1, BTN_TRIGGER) != -1)
        throw std::runtime_error("Missing control must not map to another input");
    // Captured from the user's Bluetooth Xbox 045e:0b13, not a standard-layout fixture.
    axes = {0, 1, 2, 5, 9, 10, 16, 17};
    buttons = {304, 305, 306, 307, 308, 309, 310, 311, 312, 313, 314, 315, 316, 317, 318};
    const auto raw = ReadGamepadMapping(-1);
    if (raw.axes[2] != 2 || raw.axes[3] != 3 || raw.buttons[2] != 3 || raw.buttons[3] != 4)
        throw std::runtime_error("Actual Bluetooth Xbox right-stick/X/Y mapping failed");
    std::cout << "Driver-reported Xbox axis/button mappings passed\n";
}
