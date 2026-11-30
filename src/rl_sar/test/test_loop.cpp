#include "loop.hpp"
#include <future>
#include <stdexcept>

int main()
{
    std::promise<void> entered, release;
    auto released = release.get_future().share();
    LoopFunc loop("shutdown_test", .01f, [&] { entered.set_value(); released.wait(); });
    loop.start();
    entered.get_future().wait();
    auto stopping = std::async(std::launch::async, [&] { loop.shutdown(); });
    const bool waited = stopping.wait_for(std::chrono::milliseconds(50)) == std::future_status::timeout;
    release.set_value();
    stopping.get();
    if (!waited) throw std::runtime_error("shutdown returned while callback was still using its owner");
}
