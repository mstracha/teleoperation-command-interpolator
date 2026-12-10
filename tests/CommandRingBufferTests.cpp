#include "teleoperation/CommandRingBuffer.hpp"

#include <array>
#include <cstddef>
#include <iostream>

using namespace teleoperation;

namespace
{
    int failure_count = 0;

    void expect(bool condition, const char *test_name)
    {
        if (!condition)
        {
            std::cerr << "FAILED: " << test_name << '\n';
            ++failure_count;
        }
    }

    TargetCommand commandAt(std::int64_t sender_time)
    {
        TargetCommand command{};
        command.sender_time.nanoseconds_since_sender_epoch = sender_time;
        return command;
    }
}

int main()
{
    CommandRingBuffer<8, 3> buffer;

    expect(buffer.tryPush(commandAt(0)), "first command is accepted");
    expect(buffer.tryPush(commandAt(1)), "second command is accepted");

    bool callback_called = false;
    bool visible_during_callback = true;

    expect(buffer.tryPush(commandAt(2), [&]() noexcept {
               callback_called = true;
               visible_during_callback = buffer.hasInterpolationWindow();
           }),
           "third command is accepted");

    expect(callback_called, "publication callback runs for an accepted command");
    expect(!visible_during_callback,
           "new command is not visible while publication callback runs");
    expect(buffer.hasInterpolationWindow(),
           "new command is visible after publication callback completes");
    buffer.synchronizeWithProducer();

    for (std::int64_t sender_time = 3; sender_time < 8; ++sender_time)
    {
        expect(buffer.tryPush(commandAt(sender_time)), "remaining buffer slot is accepted");
    }

    bool rejected_callback_called = false;

    expect(!buffer.tryPush(commandAt(8), [&]() noexcept { rejected_callback_called = true; }),
           "full buffer rejects another command");
    expect(!rejected_callback_called,
           "rejected command does not publish related producer metadata");

    if (failure_count != 0)
    {
        std::cerr << failure_count << " command ring buffer test(s) failed\n";
        return 1;
    }

    std::cout << "All command ring buffer tests passed\n";
    return 0;
}
