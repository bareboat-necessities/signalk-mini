#include "replay.hpp"
#include <async_event_loop.hpp>
#include <condition_variable>
#include <mutex>
#include <thread>

int main() {
    // Only the owner touches the parser, store, navigation state and scheduler.
    NavigationState<double> nav;
    Feed feed;
    feed.store.set_navigation(&nav);
    async_event_loop::EventLoop<2> loop;
    NavigationSnapshot pending{};
    std::mutex mutex;
    std::condition_variable changed;
    bool ready = false;
    constexpr int count = 256;
    std::thread reader([&] {
        for (int i = 0; i < count; ++i) {
            std::unique_lock<std::mutex> lock(mutex);
            changed.wait(lock, [&] { return ready; });
            const auto copy = pending;
            ready = false;
            lock.unlock();
            changed.notify_one();
            const auto& position = copy[Quantity::Position];
            require(position.valid && position.value == 48 + i % 2);
        }
    });
    for (int i = 0; i < count; ++i) {
        char line[96];
        std::snprintf(line, sizeof line, "GPRMC,12%02d%02d,A,%d00.000,N,01131.000,E,5,84,311226,,,A",
                      i / 60, i % 60, 48 + i % 2);
        require(feed.send(line));
        async_event_loop::EventHandle handle;
        handle = loop.on_repeat_us(100, [&] {
            require(loop.remove(handle)); // removal during callback, then slot reuse
            std::unique_lock<std::mutex> lock(mutex);
            changed.wait(lock, [&] { return !ready; });
            pending = feed.store.snapshot(feed.now);
            ready = true;
            lock.unlock();
            changed.notify_one();
        });
        require(handle.assigned());
        while (loop.valid(handle)) loop.tick();
    }
    reader.join();
    check(!ready, "All snapshot copies consumed");
    return risks ? 1 : 0;
}
