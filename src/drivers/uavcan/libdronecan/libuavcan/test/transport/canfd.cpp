/*
 * CAN FD transport: frame layout, multi-frame padding and CRC, decoding by frame format, publishers that
 * send each interface the format it runs, and service responses in the format of their request.
 */

#include <gtest/gtest.h>
#include <uavcan/build_config.hpp>

#if UAVCAN_SUPPORT_CANFD

#include <string>
#include <vector>
#include <uavcan/transport/transfer_sender.hpp>
#include <uavcan/transport/crc.hpp>
#include <uavcan/node/publisher.hpp>
#include <uavcan/node/service_server.hpp>
#include <uavcan/util/method_binder.hpp>
#include <uavcan/equipment/esc/RawCommand.hpp>
#include <uavcan/equipment/actuator/ArrayCommand.hpp>
#include <uavcan/protocol/debug/LogMessage.hpp>
#include <root_ns_a/StringService.hpp>
#include "transfer_test_helpers.hpp"
#include "can/can.hpp"
#include "../protocol/helpers.hpp"
#include "../clock.hpp"

TEST(CanFd, DlcMapping)
{
    for (unsigned len = 0; len <= 64; len++)
    {
        const uint8_t dlc = uavcan::CanFrame::dataLengthToDlc(uint8_t(len));
        EXPECT_GE(uavcan::CanFrame::dlcToDataLength(dlc), len);

        if (dlc > 0)
        {
            EXPECT_LT(uavcan::CanFrame::dlcToDataLength(uint8_t(dlc - 1)), len);
        }
    }
}

TEST(CanFd, FrameLayout)
{
    using namespace uavcan;

    uint8_t payload[14];
    for (uint8_t i = 0; i < sizeof(payload); i++)
    {
        payload[i] = uint8_t(i + 1);
    }

    // 14 payload bytes and the tail byte take a 16-byte CAN FD frame, with one zero byte before the tail byte
    Frame frame(DataTypeID(123), TransferTypeMessageBroadcast, NodeID(1), NodeID::Broadcast, TransferID(5), true);
    frame.setStartOfTransfer(true);
    frame.setEndOfTransfer(true);
    EXPECT_EQ(63, frame.getPayloadCapacity());
    ASSERT_EQ(14, frame.setPayload(payload, sizeof(payload)));

    CanFrame can;
    ASSERT_TRUE(frame.compile(can));
    EXPECT_TRUE(can.isCanFd());
    EXPECT_EQ(10, can.dlc);
    EXPECT_EQ(16, can.getDataLength());
    EXPECT_TRUE(std::equal(payload, payload + sizeof(payload), can.data));
    EXPECT_EQ(0, can.data[14]);
    EXPECT_EQ(0xC0 | 5, can.data[15]);

    // The padding comes back with the payload, and decoders ignore it
    Frame parsed;
    ASSERT_TRUE(parsed.parse(can));
    EXPECT_TRUE(parsed.isCanFd());
    EXPECT_EQ(15U, parsed.getPayloadLen());
    EXPECT_TRUE(parsed.isStartOfTransfer());
    EXPECT_TRUE(parsed.isEndOfTransfer());
    EXPECT_EQ(5, parsed.getTransferID().get());

    // Classic frames are unchanged
    Frame classic(DataTypeID(123), TransferTypeMessageBroadcast, NodeID(1), NodeID::Broadcast, TransferID(5));
    classic.setStartOfTransfer(true);
    classic.setEndOfTransfer(true);
    EXPECT_EQ(7, classic.getPayloadCapacity());
    ASSERT_EQ(7, classic.setPayload(payload, sizeof(payload)));
    ASSERT_TRUE(classic.compile(can));
    EXPECT_FALSE(can.isCanFd());
    EXPECT_EQ(8, can.dlc);
    EXPECT_EQ(0xC0 | 5, can.data[7]);
}

/**
 * The zero bytes before the tail byte of the last frame, as libcanard counts them into the transfer CRC.
 */
static unsigned libcanardPadding(unsigned payload_len)
{
    const unsigned rest = (payload_len + 2) % 63;
    return unsigned(uavcan::CanFrame::dlcToDataLength(uavcan::CanFrame::dataLengthToDlc(uint8_t(rest + 1))) - 1) - rest;
}

TEST(CanFd, MultiFrameTransfer)
{
    // Last frames that come out full, padded by a few bytes, and padded by the most a DLC step needs (48 to 64)
    static const unsigned Lengths[] = { 64, 124, 100, 133, 200, 300 };

    for (unsigned len : Lengths)
    {
        uavcan::PoolAllocator<uavcan::MemPoolBlockSize * 100, uavcan::MemPoolBlockSize> pool;
        SystemClockMock clock(100);
        CanDriverMock driver(1, clock);
        driver.ifaces[0].canfd = true;
        uavcan::Dispatcher dispatcher(driver, pool, clock);
        ASSERT_TRUE(dispatcher.setNodeID(64));

        const uavcan::DataTypeDescriptor type = makeDataType(uavcan::DataTypeKindMessage, 1);
        uavcan::TransferSender sender(dispatcher, type, uavcan::CanTxQueue::Volatile);

        std::string payload;
        for (unsigned i = 0; i < len; i++)
        {
            payload += char('a' + (i % 26));
        }

        const unsigned padding = libcanardPadding(len);
        const unsigned num_frames = (len + 2 + 62) / 63;
        const int res = sender.send(reinterpret_cast<const uint8_t*>(payload.c_str()), len,
                                    tsMono(1000000), uavcan::MonotonicTime(), uavcan::TransferTypeMessageBroadcast,
                                    uavcan::NodeID::Broadcast, uavcan::TransferID(3), 1, true);
        ASSERT_EQ(int(num_frames), res) << "len " << len;
        ASSERT_EQ(num_frames, driver.ifaces[0].tx.size());

        std::vector<uavcan::CanFrame> frames;
        while (!driver.ifaces[0].tx.empty())
        {
            frames.push_back(driver.ifaces[0].tx.front().frame);
            driver.ifaces[0].tx.pop();
        }

        for (size_t i = 0; i < frames.size(); i++)
        {
            EXPECT_TRUE(frames[i].isCanFd());

            if ((i + 1) < frames.size())
            {
                EXPECT_EQ(64, frames[i].getDataLength()) << "len " << len << " frame " << i;
            }
        }

        // The last frame carries the rest of the payload, then the zero padding, then the tail byte
        const unsigned last_payload = (len + 2) - 63 * (num_frames - 1);
        EXPECT_EQ(last_payload + padding + 1, frames.back().getDataLength()) << "len " << len;
        for (unsigned i = 0; i < padding; i++)
        {
            EXPECT_EQ(0, frames.back().data[last_payload + i]);
        }

        // The transfer CRC covers that padding
        uavcan::TransferCRC crc = type.getSignature().toTransferCRC();
        crc.add(reinterpret_cast<const uint8_t*>(payload.c_str()), len);
        for (unsigned i = 0; i < padding; i++)
        {
            crc.add(uint8_t(0));
        }
        EXPECT_EQ(crc.get(), uint16_t(frames[0].data[0] | (frames[0].data[1] << 8))) << "len " << len;

        // A receiver reassembles the padding with the payload, so its buffer needs room for it
        uavcan::TransferPerfCounter perf;
        TestListener roomy(perf, type, uint16_t(len + 15), pool);
        TestListener tight(perf, type, uint16_t(len), pool);

        for (size_t i = 0; i < frames.size(); i++)
        {
            uavcan::CanRxFrame can_rx;
            static_cast<uavcan::CanFrame&>(can_rx) = frames[i];
            can_rx.ts_mono = tsMono(100 + i);
            uavcan::RxFrame rx;
            ASSERT_TRUE(rx.parse(can_rx));
            roomy.handleFrame(rx);
            tight.handleFrame(rx);
        }

        const Transfer expected(tsMono(100), uavcan::UtcTime(), uavcan::TransferPriority::Default,
                                uavcan::TransferTypeMessageBroadcast, 3, 64, uavcan::NodeID::Broadcast,
                                payload + std::string(padding, '\0'), type);
        EXPECT_TRUE(roomy.matchAndPop(expected)) << "len " << len;
        EXPECT_EQ(padding == 0, !tight.isEmpty()) << "len " << len;
    }
}

TEST(CanFd, ClassicMultiFrameOnCanFdBuild)
{
    // A classic multi-frame transfer takes 7 payload bytes per frame and no padding, whatever the build supports
    uavcan::PoolAllocator<uavcan::MemPoolBlockSize * 100, uavcan::MemPoolBlockSize> pool;
    SystemClockMock clock(100);
    CanDriverMock driver(1, clock);
    driver.ifaces[0].canfd = true;
    uavcan::Dispatcher dispatcher(driver, pool, clock);
    ASSERT_TRUE(dispatcher.setNodeID(64));

    const uavcan::DataTypeDescriptor type = makeDataType(uavcan::DataTypeKindMessage, 1);
    uavcan::TransferSender sender(dispatcher, type, uavcan::CanTxQueue::Volatile);

    const std::string payload = "Twelve bytes";
    ASSERT_EQ(2, sender.send(reinterpret_cast<const uint8_t*>(payload.c_str()), unsigned(payload.length()),
                             tsMono(1000000), uavcan::MonotonicTime(), uavcan::TransferTypeMessageBroadcast,
                             uavcan::NodeID::Broadcast));

    std::string reassembled;
    for (unsigned i = 0; i < 2; i++)
    {
        const uavcan::CanFrame frame = driver.ifaces[0].tx.front().frame;
        driver.ifaces[0].tx.pop();
        EXPECT_FALSE(frame.isCanFd());
        const unsigned skip = (i == 0) ? 2 : 0;     // the CRC
        reassembled.append(reinterpret_cast<const char*>(frame.data) + skip, frame.getDataLength() - 1 - skip);
    }
    EXPECT_EQ(payload, reassembled);
}

TEST(CanFd, PublishAndDecodeByFormat)
{
    InterlinkedTestNodesWithSysClock nodes;
    nodes.can_a.canfd = true;
    nodes.can_b.canfd = true;

    uavcan::GlobalDataTypeRegistry::instance().reset();
    uavcan::DefaultDataTypeRegistrator<uavcan::equipment::esc::RawCommand> _reg1;
    uavcan::DefaultDataTypeRegistrator<uavcan::protocol::debug::LogMessage> _reg2;

    SubscriberWithCollector<uavcan::equipment::esc::RawCommand> raw_sub(nodes.b);
    SubscriberWithCollector<uavcan::protocol::debug::LogMessage> log_sub(nodes.b);
    ASSERT_LE(0, raw_sub.start());
    ASSERT_LE(0, log_sub.start());

    uavcan::Publisher<uavcan::equipment::esc::RawCommand> raw_pub(nodes.a);
    uavcan::Publisher<uavcan::protocol::debug::LogMessage> log_pub(nodes.a);
    raw_pub.allowCanFd();
    log_pub.allowCanFd();

    // Eight commands and their array length fit one CAN FD frame; classic CAN takes three without the length
    uavcan::equipment::esc::RawCommand raw;
    for (int i = 0; i < 8; i++)
    {
        raw.cmd.push_back(int16_t(i * 1000 - 4000));
    }
    ASSERT_LE(0, raw_pub.broadcast(raw));
    ASSERT_LE(0, nodes.spinBoth(uavcan::MonotonicDuration::fromMSec(10)));

    ASSERT_EQ(1U, nodes.can_a.sent.size());
    EXPECT_TRUE(nodes.can_a.sent[0].isCanFd());
    EXPECT_EQ(16, nodes.can_a.sent[0].getDataLength());
    ASSERT_TRUE(raw_sub.collector.msg.get());
    EXPECT_TRUE(raw == *raw_sub.collector.msg);

    // A multi-frame CAN FD transfer whose tail array is followed by padding
    uavcan::protocol::debug::LogMessage log;
    log.source = "canfd";
    log.text = "The quick brown fox jumps over the lazy dog, and then it does it again, twice, at 4 Mbit/s";
    nodes.can_a.sent.clear();
    ASSERT_LE(0, log_pub.broadcast(log));
    ASSERT_LE(0, nodes.spinBoth(uavcan::MonotonicDuration::fromMSec(10)));

    ASSERT_EQ(2U, nodes.can_a.sent.size());
    EXPECT_TRUE(nodes.can_a.sent[0].isCanFd());
    EXPECT_TRUE(nodes.can_a.sent[1].isCanFd());
    ASSERT_TRUE(log_sub.collector.msg.get());
    EXPECT_TRUE(log == *log_sub.collector.msg);

    // A publisher that hasn't opted in stays classic on a CAN FD interface, and decodes with tail array optimization
    uavcan::Publisher<uavcan::equipment::esc::RawCommand> classic_pub(nodes.a);
    raw_sub.collector.msg.reset();
    raw.cmd[0] = 1234;
    nodes.can_a.sent.clear();
    ASSERT_LE(0, classic_pub.broadcast(raw));
    ASSERT_LE(0, nodes.spinBoth(uavcan::MonotonicDuration::fromMSec(10)));

    ASSERT_EQ(3U, nodes.can_a.sent.size());
    for (size_t i = 0; i < nodes.can_a.sent.size(); i++)
    {
        EXPECT_FALSE(nodes.can_a.sent[i].isCanFd());
    }
    ASSERT_TRUE(raw_sub.collector.msg.get());
    EXPECT_TRUE(raw == *raw_sub.collector.msg);
}

TEST(CanFd, EachInterfaceGetsItsFormat)
{
    // Classic CAN on interface 0, CAN FD on interface 1, and the publisher selects both
    SystemClockDriver clock;
    CanDriverMock driver(2, clock);
    driver.ifaces[1].canfd = true;
    TestNode node(driver, clock, 1);

    uavcan::GlobalDataTypeRegistry::instance().reset();
    uavcan::DefaultDataTypeRegistrator<uavcan::equipment::esc::RawCommand> _reg;

    uavcan::Publisher<uavcan::equipment::esc::RawCommand> pub(node);
    pub.allowCanFd();
    ASSERT_EQ(0x02, pub.getTransferSender().getCanFdIfaceMask());

    uavcan::equipment::esc::RawCommand raw;
    for (int i = 0; i < 8; i++)
    {
        raw.cmd.push_back(int16_t(i * 100));
    }

    for (int round = 0; round < 2; round++)
    {
        ASSERT_LE(0, pub.broadcast(raw));

        ASSERT_EQ(3U, driver.ifaces[0].tx.size());
        ASSERT_EQ(1U, driver.ifaces[1].tx.size());

        const uavcan::CanFrame fd = driver.ifaces[1].tx.front().frame;
        driver.ifaces[1].tx.pop();
        EXPECT_TRUE(fd.isCanFd());
        const uint8_t tid = fd.data[fd.getDataLength() - 1] & 0x1F;
        EXPECT_EQ(round, tid);

        // One transfer ID for both formats
        while (!driver.ifaces[0].tx.empty())
        {
            const uavcan::CanFrame classic = driver.ifaces[0].tx.front().frame;
            driver.ifaces[0].tx.pop();
            EXPECT_FALSE(classic.isCanFd());
            EXPECT_EQ(tid, classic.data[classic.getDataLength() - 1] & 0x1F);
        }
    }

    // Selecting only the classic interface sends no CAN FD
    pub.getTransferSender().setIfaceMask(0x01);
    EXPECT_EQ(0, pub.getTransferSender().getCanFdIfaceMask());
    ASSERT_LE(0, pub.broadcast(raw));
    EXPECT_EQ(3U, driver.ifaces[0].tx.size());
    EXPECT_EQ(0U, driver.ifaces[1].tx.size());
}

TEST(CanFd, FifteenServosTakeOneFrame)
{
    // The servo controller's ArrayCommand at its 15-actuator maximum
    SystemClockDriver clock;
    CanDriverMock driver(2, clock);
    driver.ifaces[1].canfd = true;
    TestNode node(driver, clock, 1);

    uavcan::GlobalDataTypeRegistry::instance().reset();
    uavcan::DefaultDataTypeRegistrator<uavcan::equipment::actuator::ArrayCommand> _reg;

    uavcan::Publisher<uavcan::equipment::actuator::ArrayCommand> pub(node);
    pub.allowCanFd();

    uavcan::equipment::actuator::ArrayCommand msg;
    for (int i = 0; i < 15; i++)
    {
        uavcan::equipment::actuator::Command cmd;
        cmd.actuator_id = uint8_t(i);
        cmd.command_type = uavcan::equipment::actuator::Command::COMMAND_TYPE_UNITLESS;
        cmd.command_value = float(i) / 15.F;
        msg.commands.push_back(cmd);
    }

    ASSERT_LE(0, pub.broadcast(msg));
    EXPECT_EQ(9U, driver.ifaces[0].tx.size());
    ASSERT_EQ(1U, driver.ifaces[1].tx.size());
    EXPECT_TRUE(driver.ifaces[1].tx.front().frame.isCanFd());
}

namespace
{

struct LongAnswer
{
    unsigned requests = 0;
    std::string last_request;

    void handle(const uavcan::ReceivedDataStructure<root_ns_a::StringService::Request>& request,
                root_ns_a::StringService::Response& response)
    {
        requests++;
        last_request = request.string_request.c_str();
        // The type's 64-byte maximum: two CAN FD frames with the length, ten classic frames without it
        response.string_response = "The quick brown fox jumps over the lazy dog, then does it again.";
    }

    typedef uavcan::MethodBinder<LongAnswer*,
        void (LongAnswer::*)(const uavcan::ReceivedDataStructure<root_ns_a::StringService::Request>&,
                             root_ns_a::StringService::Response&)> Binder;
};

}

TEST(CanFd, ServiceResponseInRequestFormat)
{
    InterlinkedTestNodesWithSysClock nodes;
    nodes.can_a.canfd = true;
    nodes.can_b.canfd = true;

    uavcan::GlobalDataTypeRegistry::instance().reset();
    uavcan::DefaultDataTypeRegistrator<root_ns_a::StringService> _reg;

    LongAnswer answer;
    uavcan::ServiceServer<root_ns_a::StringService, LongAnswer::Binder> server(nodes.b);
    ASSERT_LE(0, server.start(LongAnswer::Binder(&answer, &LongAnswer::handle)));

    // Requests the way a client sends them, in both formats from one node on a CAN FD interface
    uavcan::GenericPublisher<root_ns_a::StringService, root_ns_a::StringService::Request>
        requester(nodes.a, uavcan::MonotonicDuration::fromMSec(100));
    ASSERT_LE(0, requester.init());
    root_ns_a::StringService::Request request;

    request.string_request = "in CAN FD";
    requester.allowCanFd();
    ASSERT_LE(0, requester.publish(request, uavcan::TransferTypeServiceRequest, nodes.b.getNodeID(),
                                   uavcan::TransferID(0)));
    ASSERT_LE(0, nodes.spinBoth(uavcan::MonotonicDuration::fromMSec(10)));

    ASSERT_EQ(1U, answer.requests);
    EXPECT_EQ("in CAN FD", answer.last_request);
    ASSERT_EQ(2U, nodes.can_b.sent.size());
    for (size_t i = 0; i < nodes.can_b.sent.size(); i++)
    {
        EXPECT_TRUE(nodes.can_b.sent[i].isCanFd());
    }

    request.string_request = "in classic CAN";
    requester.allowCanFd(false);
    nodes.can_b.sent.clear();
    ASSERT_LE(0, requester.publish(request, uavcan::TransferTypeServiceRequest, nodes.b.getNodeID(),
                                   uavcan::TransferID(1)));
    ASSERT_LE(0, nodes.spinBoth(uavcan::MonotonicDuration::fromMSec(10)));

    ASSERT_EQ(2U, answer.requests);
    EXPECT_EQ("in classic CAN", answer.last_request);
    ASSERT_EQ(10U, nodes.can_b.sent.size());
    for (size_t i = 0; i < nodes.can_b.sent.size(); i++)
    {
        EXPECT_FALSE(nodes.can_b.sent[i].isCanFd());
    }
}

#endif
