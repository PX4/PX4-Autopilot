/*
 * Copyright (C) 2014 Pavel Kirienko <pavel.kirienko@gmail.com>
 */

#include <uavcan/transport/transfer_sender.hpp>
#include <uavcan/debug.hpp>
#include <cassert>


namespace uavcan
{

void TransferSender::registerError() const
{
    dispatcher_.getTransferPerfCounter().addError();
}

void TransferSender::init(const DataTypeDescriptor& dtid, CanTxQueue::Qos qos)
{
    UAVCAN_ASSERT(!isInitialized());

    qos_          = qos;
    data_type_id_ = dtid.getID();
    crc_base_     = dtid.getSignature().toTransferCRC();
}

uint8_t TransferSender::getCanFdIfaceMask() const
{
#if UAVCAN_SUPPORT_CANFD
    if (!allow_canfd_)
    {
        return 0;
    }

    const ICanDriver& driver = dispatcher_.getCanIOManager().getCanDriver();
    const uint8_t num_ifaces = dispatcher_.getCanIOManager().getNumIfaces();
    uint8_t mask = 0;

    for (uint8_t i = 0; i < num_ifaces; i++)
    {
        const ICanIface* const iface = driver.getIface(i);

        if (((iface_mask_ & (1U << i)) != 0) && (iface != UAVCAN_NULLPTR) && iface->isCanFd())
        {
            mask = uint8_t(mask | (1U << i));
        }
    }

    return mask;
#else
    return 0;
#endif
}

/**
 * The zero bytes between the payload and the tail byte of the last frame of a multi-frame transfer. Every frame
 * before the last one is full, and the transfer CRC covers this padding.
 */
static unsigned getLastFramePadding(unsigned payload_len, unsigned frame_payload_capacity)
{
    const unsigned last_frame_len = (payload_len + TransferCRC::NumBytes) % frame_payload_capacity;

    if (last_frame_len == 0)
    {
        return 0;
    }

    const uint8_t data_len = CanFrame::dlcToDataLength(CanFrame::dataLengthToDlc(uint8_t(last_frame_len + 1U)));
    return unsigned(data_len - 1U) - last_frame_len;
}

int TransferSender::send(const uint8_t* payload, unsigned payload_len, MonotonicTime tx_deadline,
                         MonotonicTime blocking_deadline, TransferType transfer_type, NodeID dst_node_id,
                         TransferID tid) const
{
    return send(payload, payload_len, tx_deadline, blocking_deadline, transfer_type, dst_node_id, tid,
                iface_mask_, false);
}

int TransferSender::send(const uint8_t* payload, unsigned payload_len, MonotonicTime tx_deadline,
                         MonotonicTime blocking_deadline, TransferType transfer_type, NodeID dst_node_id,
                         TransferID tid, uint8_t iface_mask, bool canfd) const
{
#if !UAVCAN_SUPPORT_CANFD
    if (canfd)
    {
        return -ErrLogic;
    }
#endif

    Frame frame(data_type_id_, transfer_type, dispatcher_.getNodeID(), dst_node_id, tid, canfd);

    frame.setPriority(priority_);
    frame.setStartOfTransfer(true);

    UAVCAN_TRACE("TransferSender", "%s", frame.toString().c_str());

    /*
     * Checking if we're allowed to send.
     * In passive mode we can send only anonymous transfers, if they are enabled.
     */
    if (dispatcher_.isPassiveMode())
    {
        const bool allow = allow_anonymous_transfers_ &&
                           (transfer_type == TransferTypeMessageBroadcast) &&
                           (int(payload_len) <= frame.getPayloadCapacity());
        if (!allow)
        {
            return -ErrPassiveMode;
        }
    }

    dispatcher_.getTransferPerfCounter().addTxTransfer();

    /*
     * Sending frames
     */
    if (frame.getPayloadCapacity() >= payload_len)           // Single Frame Transfer
    {
        const int res = frame.setPayload(payload, payload_len);
        if (res != int(payload_len))
        {
            UAVCAN_ASSERT(0);
            UAVCAN_TRACE("TransferSender", "Frame payload write failure, %i", res);
            registerError();
            return (res < 0) ? res : -ErrLogic;
        }

        frame.setEndOfTransfer(true);
        UAVCAN_ASSERT(frame.isStartOfTransfer() && frame.isEndOfTransfer() && !frame.getToggle());

        const CanIOFlags flags = frame.getSrcNodeID().isUnicast() ? flags_ : (flags_ | CanIOFlagAbortOnError);

        return dispatcher_.send(frame, tx_deadline, blocking_deadline, qos_, flags, iface_mask);
    }
    else                                                   // Multi Frame Transfer
    {
        UAVCAN_ASSERT(!dispatcher_.isPassiveMode());
        UAVCAN_ASSERT(frame.getSrcNodeID().isUnicast());

        int offset = 0;
        {
            TransferCRC crc = crc_base_;
            crc.add(payload, payload_len);

            const unsigned padding = getLastFramePadding(payload_len, frame.getPayloadCapacity());
            for (unsigned i = 0; i < padding; i++)
            {
                crc.add(uint8_t(0));
            }

            uint8_t buf[Frame::MaxPayloadCapacity];

            buf[0] = uint8_t(crc.get() & 0xFFU);       // Transfer CRC, little endian
            buf[1] = uint8_t((crc.get() >> 8) & 0xFF);
            const unsigned first_len = min(payload_len, unsigned(frame.getPayloadCapacity() - TransferCRC::NumBytes));
            (void)copy(payload, payload + first_len, buf + TransferCRC::NumBytes);

            const int write_res = frame.setPayload(buf, first_len + TransferCRC::NumBytes);
            if (write_res < 2)
            {
                UAVCAN_TRACE("TransferSender", "Frame payload write failure, %i", write_res);
                registerError();
                return write_res;
            }
            offset = write_res - 2;
            UAVCAN_ASSERT(int(payload_len) > offset);
        }

        int num_sent = 0;

        while (true)
        {
            const int send_res = dispatcher_.send(frame, tx_deadline, blocking_deadline, qos_, flags_, iface_mask);
            if (send_res < 0)
            {
                registerError();
                return send_res;
            }

            num_sent++;
            if (frame.isEndOfTransfer())
            {
                return num_sent;  // Number of frames transmitted
            }

            frame.setStartOfTransfer(false);
            frame.flipToggle();

            UAVCAN_ASSERT(offset >= 0);
            const int write_res = frame.setPayload(payload + offset, payload_len - unsigned(offset));
            if (write_res < 0)
            {
                UAVCAN_TRACE("TransferSender", "Frame payload write failure, %i", write_res);
                registerError();
                return write_res;
            }

            offset += write_res;
            UAVCAN_ASSERT(offset <= int(payload_len));
            if (offset >= int(payload_len))
            {
                frame.setEndOfTransfer(true);
            }
        }
    }

    UAVCAN_ASSERT(0);
    return -ErrLogic; // Return path analysis is apparently broken. There should be no warning, this 'return' is unreachable.
}

int TransferSender::allocateTransferID(MonotonicTime tx_deadline, TransferType transfer_type, NodeID dst_node_id,
                                       TransferID& out_tid) const
{
    /*
     * TODO: TID is not needed for anonymous transfers, this part of the code can be skipped?
     */
    const OutgoingTransferRegistryKey otr_key(data_type_id_, transfer_type, dst_node_id);

    UAVCAN_ASSERT(!tx_deadline.isZero());
    const MonotonicTime otr_deadline = tx_deadline + max(max_transfer_interval_ * 2,
                                                         OutgoingTransferRegistry::MinEntryLifetime);

    TransferID* const tid = dispatcher_.getOutgoingTransferRegistry().accessOrCreate(otr_key, otr_deadline);
    if (tid == UAVCAN_NULLPTR)
    {
        UAVCAN_TRACE("TransferSender", "OTR access failure, dtid=%d tt=%i",
                     int(data_type_id_.get()), int(transfer_type));
        return -ErrMemory;
    }

    out_tid = tid->get();
    tid->increment();
    return 0;
}

int TransferSender::send(const uint8_t* payload, unsigned payload_len, MonotonicTime tx_deadline,
                         MonotonicTime blocking_deadline, TransferType transfer_type, NodeID dst_node_id) const
{
    TransferID this_tid;
    const int res = allocateTransferID(tx_deadline, transfer_type, dst_node_id, this_tid);
    if (res < 0)
    {
        return res;
    }

    return send(payload, payload_len, tx_deadline, blocking_deadline, transfer_type,
                dst_node_id, this_tid);
}

}
