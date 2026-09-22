#include "rl_sdk.hpp"
#include <cmath>

static void require(bool ok, const char* message)
{
    if (!ok) throw std::runtime_error(message);
}

static void near(float actual, float expected)
{
    require(std::isfinite(actual) && std::abs(actual - expected) < 1e-5f, "DreamWaQ value mismatch");
}

struct Harness : RL
{
    std::vector<float> Forward() override { return ForwardDreamWaQ(); }
    void GetState(RobotState<float>*) override {}
    void SetCommand(const RobotCommand<float>*) override {}
};

struct CaptureModel : InferenceRuntime::Model
{
    std::vector<std::vector<float>> inputs;
    bool load(const std::string&) override { return true; }
    bool is_loaded() const override { return true; }
    std::string get_model_type() const override { return "test"; }
    std::vector<float> forward(const std::vector<std::vector<float>>& values) override
    {
        inputs = values;
        std::vector<float> actions(16);
        for (int i = 0; i < 16; ++i) actions[i] = i + .5f;
        return actions;
    }
};

int main()
{
    try
    {
        Harness rl;
        rl.InitRL("0315/dreamwaq");
        near(rl.params.Get<std::vector<float>>("rl_kp")[0], 40);
        near(rl.params.Get<std::vector<float>>("rl_kd")[0], 1);
        near(rl.params.Get<std::vector<float>>("rl_kd")[12], .5f);
        near(rl.params.Get<std::vector<float>>("stand_dof_pos")[1], .79f);
        near(rl.params.Get<std::vector<float>>("default_dof_pos")[1], .81f);
        // Independent hardware-to-policy ordering from the remote V2 configuration.
        const std::vector<int> order{0, 1, 2, 12, 3, 4, 5, 13, 6, 7, 8, 14, 9, 10, 11, 15};
        auto capture = std::make_unique<CaptureModel>();
        auto* model = capture.get();
        rl.model = std::move(capture);
        rl.obs.commands = {.2f, -.3f, .4f};
        rl.obs.ang_vel = {1, 2, 3};
        for (int i = 0; i < 16; ++i)
        {
            rl.obs.dof_pos[i] = i * .1f;
            rl.obs.dof_vel[i] = i;
            rl.obs.actions[i] = 10 + i;
        }
        auto actions = rl.ForwardDreamWaQ();
        require(model->inputs.size() == 2 && model->inputs[0].size() == 73 && model->inputs[1].size() == 365,
                "DreamWaQ dual-input contract");
        const auto frame = model->inputs[0];
        near(frame[0], .25f); near(frame[1], .5f); near(frame[2], .75f);
        near(frame[5], -1); near(frame[6], .4f); near(frame[7], -.6f); near(frame[8], .1f);
        const auto defaults = rl.params.Get<std::vector<float>>("default_dof_pos");
        for (int i = 0; i < 16; ++i)
        {
            int j = order[i];
            near(frame[9 + i], j >= 12 ? 0 : j * .1f - defaults[j]);
            near(frame[25 + i], j * .05f);
            near(frame[41 + i], j >= 12 ? 0 : j * .1f);
            near(frame[57 + i], 10 + j);
            near(actions[j], i + .5f);
        }
        for (int i = 0; i < 292; ++i) near(model->inputs[1][i], 0);
        for (int i = 0; i < 73; ++i) near(model->inputs[1][292 + i], i >= 6 && i < 9 ? 0 : frame[i]);
        rl.obs.actions = actions;
        rl.obs.commands = {0, 0, 0};
        actions = rl.ForwardDreamWaQ();
        near(actions[12], 3.5f); // Remote default commandDeadThreshold is zero: no basic_walk wheel gate.
        near(model->inputs[0][60], 3.5f);
        near(model->inputs[1][219], frame[0]);
        near(model->inputs[1][225], 0);
        rl.ComputeOutput(actions, rl.output_dof_pos, rl.output_dof_vel, rl.output_dof_tau);
        near(rl.output_dof_vel[12], 35);
        near(rl.output_dof_vel[15], 100);
        near(rl.output_dof_pos[0], .125f);
        near(rl.output_dof_tau[0], 0);
        rl.InitRL("0315/dreamwaq");
        const auto real = rl.ForwardDreamWaQ();
        require(real.size() == 16, "Real DreamWaQ output size");
        for (float value : real) require(std::isfinite(value), "Nonfinite ONNX output");
        bool rejected = false;
        try { RL::ValidateBasicWalkModel(std::string(POLICY_DIR) + "/0315/dreamwaq/policy_0913-dwq-795.onnx"); }
        catch (const std::exception&) { rejected = true; }
        require(rejected, "DreamWaQ accepted as basic_walk");
        rl.InitRL("0315/basic_walk");
        require(!rl.params.Has("policy_joint_order"), "DreamWaQ config leaked into basic_walk");
        near(rl.params.Get<std::vector<float>>("rl_kp")[0], 30);
        std::cout << "DreamWaQ dual input, history, mapping, PD, real ONNX and profile isolation passed\n";
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
