#ifndef RL_SAR_REMOTE_CONTROL_HPP
#define RL_SAR_REMOTE_CONTROL_HPP

#include "rl_sdk.hpp"
#include <chrono>
#include <sstream>

// Access under the simulator mutex so axes, mode and receipt time form one packet.
class RemoteControl
{
public:
    using Clock = std::chrono::steady_clock;

    bool Receive(const std::string& packet, Clock::time_point now = Clock::now())
    {
        std::array<float, 3> axes{};
        int state = 0;
        unsigned seen = 0;
        std::istringstream fields(packet);
        std::string field;
        while (std::getline(fields, field, '&'))
        {
            const auto equals = field.find('=');
            if (equals == std::string::npos) return false;
            const auto key = field.substr(0, equals);
            const auto value = field.substr(equals + 1);
            const int index = key == "x" ? 0 : key == "y" ? 1 : key == "yaw" ? 2 : key == "state" ? 3 : -1;
            if (index < 0 || (seen & (1u << index))) return false;
            seen |= 1u << index;
            if (index == 3)
            {
                if (value == "getup") state = 1;
                else if (value == "locomotion") state = 2;
                else if (value == "getdown") state = 3;
                else if (value == "passive") state = 4;
                else return false;
            }
            else
            {
                try
                {
                    size_t used = 0;
                    const float value_float = std::stof(value, &used);
                    if (used != value.size() || !std::isfinite(value_float)) return false;
                    const float limit = index == 1 ? .8f : 1.5f;
                    axes[index] = std::clamp(value_float, -limit, limit);
                }
                catch (const std::exception&) { return false; }
            }
        }
        if (!seen) return false;
        axes_ = axes;
        if (state) state_ = state;
        received_ = now;
        pending_ = active_ = true;
        return true;
    }

    int Apply(Control& control, bool local_joystick, Clock::time_point now = Clock::now())
    {
        if (!active_) return 0;
        if (now - received_ >= std::chrono::milliseconds(500))
        {
            if (owns_velocity_ && !local_joystick) control.x = control.y = control.yaw = 0;
            active_ = pending_ = owns_velocity_ = false;
            state_ = 0;
            return 0;
        }
        const bool moving = axes_[0] != 0 || axes_[1] != 0 || axes_[2] != 0;
        if (moving || (pending_ && !local_joystick))
        {
            control.x = axes_[0];
            control.y = axes_[1];
            control.yaw = axes_[2];
            owns_velocity_ = moving;
        }
        pending_ = false;
        const int state = state_;
        state_ = 0;
        return state;
    }

private:
    std::array<float, 3> axes_{};
    Clock::time_point received_{};
    int state_ = 0;
    bool pending_ = false;
    bool active_ = false;
    bool owns_velocity_ = false;
};
#endif
