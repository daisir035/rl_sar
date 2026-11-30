#include "remote_control.hpp"
#include <stdexcept>

static void require(bool ok, const char* message)
{
    if (!ok) throw std::runtime_error(message);
}

int main()
{
    RemoteControl remote;
    Control control;
    const auto now = std::chrono::steady_clock::now();
    require(remote.Receive("x=0.5&y=-0.2&yaw=0.3&state=locomotion", now), "valid packet rejected");
    require(remote.Apply(control, false, now) == 2 && control.x == .5f, "packet not applied");
    require(remote.Apply(control, false, now) == 0, "mode repeated");
    remote.Apply(control, false, now + std::chrono::seconds(1));
    require(control.x == 0 && control.y == 0 && control.yaw == 0, "lost connection retained velocity");
    control.x = .7f;
    remote.Apply(control, false, now + std::chrono::seconds(2));
    require(control.x == .7f, "expired remote blocks keyboard");
    require(remote.Receive("x=0&y=0&yaw=0", now), "zero rejected");
    remote.Apply(control, false, now);
    control.x = .4f;
    remote.Apply(control, false, now);
    require(control.x == .4f, "old zero repeatedly overwrites keyboard");
    remote.Receive("x=0.5", now);
    remote.Apply(control, false, now);
    control.x = .8f;
    remote.Apply(control, true, now + std::chrono::seconds(1));
    require(control.x == .8f, "expiry erased live local joystick");
    for (const auto* packet : {"x=nan", "x=inf", "y=-inf", "x=1junk", "x=", "x=1&x=2", "state=typo", "garbage", "x=0&bad=1"})
        require(!remote.Receive(packet, now), "malformed packet accepted");
    remote.Receive("x=99&y=-99&yaw=99", now);
    remote.Apply(control, false, now);
    require(control.x == 1.5f && control.y == -.8f && control.yaw == 1.5f, "pose commands unbounded");
    remote.Receive("state=locomotion", now);
    require(remote.Apply(control, false, now + std::chrono::seconds(1)) == 0, "stale mode executed");
}
