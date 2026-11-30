#pragma once

#include <cmath>
#include <mujoco/mujoco.h>

inline void FollowRobotCamera(mjvCamera& camera, const mjData* data, int body, bool initialize)
{
    if (body < 0) return;
    if (initialize)
    {
        camera.type = mjCAMERA_TRACKING;
        camera.trackbodyid = body;
        camera.fixedcamid = -1;
        camera.distance = 2.5;
        camera.elevation = -20;
        mju_copy3(camera.lookat, data->xpos + 3 * body);
    }
    if (camera.type == mjCAMERA_TRACKING && camera.trackbodyid == body)
    {
        // MuJoCo azimuth is the viewing direction; align it with the body's +X.
        const mjtNum* rotation = data->xmat + 9 * body;
        camera.azimuth = std::atan2(rotation[3], rotation[0]) * 180 / mjPI;
    }
}
