#include "fairino_hardware/recovery_transport.hpp"
#include <gtest/gtest.h>
#include <atomic>
#include <future>

using fairino_hardware::InterruptibleJogRpc;
using namespace std::chrono_literals;

TEST(RecoveryTransport, StopIsImmediateAndRepeatedAfterLateJogAcknowledgement)
{
    InterruptibleJogRpc rpc;
    std::promise<void> started, release;
    auto released = release.get_future();
    std::atomic<int> stops{0};
    auto stop = [&]() {++stops; return 0;};
    auto result = std::async(std::launch::async, [&]() {
        return rpc.run([&]() {started.set_value(); released.wait(); return 0;}, stop);
    });
    ASSERT_EQ(started.get_future().wait_for(1s), std::future_status::ready);
    EXPECT_EQ(rpc.stop_if_active(stop), 0);
    EXPECT_EQ(stops, 1);
    EXPECT_EQ(result.wait_for(0s), std::future_status::timeout);
    release.set_value();
    EXPECT_EQ(result.get(), -1);
    EXPECT_EQ(stops, 2);
    EXPECT_FALSE(rpc.stop_if_active(stop));
    EXPECT_EQ(rpc.run([]() {return 0;}, stop), 0);
    EXPECT_EQ(stops, 2);
}

TEST(RecoveryTransport, FailedOrThrowingJogDoesNotLeaveActiveStopBypass)
{
    InterruptibleJogRpc rpc;
    int stops = 0;
    auto stop = [&]() {++stops; return 0;};
    EXPECT_EQ(rpc.run([]() {return 14;}, stop), 14);
    EXPECT_FALSE(rpc.stop_if_active(stop));
    EXPECT_THROW(rpc.run([]() -> int {throw std::invalid_argument("bad jog");}, stop),
        std::invalid_argument);
    EXPECT_EQ(stops, 1);
    EXPECT_FALSE(rpc.stop_if_active(stop));
}

TEST(RecoveryTransport, TornAndWrongVersionStateCopiesAreRejected)
{
    ROBOT_STATE_PKG state{};
    state.frame_head = 0x5a5a;
    state.data_len = sizeof(state) - 7;
    auto * bytes = reinterpret_cast<uint8_t *>(&state);
    for (size_t i = 0; i < sizeof(state) - 2; ++i) {state.check_sum += bytes[i];}
    EXPECT_TRUE(fairino_hardware::valid_state_snapshot(state));
    bytes[100] ^= 1;
    EXPECT_FALSE(fairino_hardware::valid_state_snapshot(state));
    bytes[100] ^= 1;
    --state.data_len;
    EXPECT_FALSE(fairino_hardware::valid_state_snapshot(state));
}
