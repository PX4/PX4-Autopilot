/*
 * Copyright (C) 2014 Pavel Kirienko <pavel.kirienko@gmail.com>
 */

#include <uavcan/node/generic_publisher.hpp>

namespace uavcan
{

bool GenericPublisherBase::isInited() const
{
    return sender_.isInitialized();
}

int GenericPublisherBase::doInit(DataTypeKind dtkind, const char* dtname, CanTxQueue::Qos qos)
{
    if (isInited())
    {
        return 0;
    }

    GlobalDataTypeRegistry::instance().freeze();

    const DataTypeDescriptor* const descr = GlobalDataTypeRegistry::instance().find(dtkind, dtname);
    if (descr == UAVCAN_NULLPTR)
    {
        UAVCAN_TRACE("GenericPublisher", "Type [%s] is not registered", dtname);
        return -ErrUnknownDataType;
    }

    sender_.init(*descr, qos);

    return 0;
}

MonotonicTime GenericPublisherBase::getTxDeadline() const
{
    return node_.getMonotonicTime() + tx_timeout_;
}

int GenericPublisherBase::genericPublish(const StaticTransferBufferImpl& buffer, TransferType transfer_type,
                                         NodeID dst_node_id, TransferID* tid, MonotonicTime blocking_deadline)
{
    if (tid)
    {
        return sender_.send(buffer.getRawPtr(), buffer.getMaxWritePos(), getTxDeadline(),
                            blocking_deadline, transfer_type, dst_node_id, *tid);
    }
    else
    {
        return sender_.send(buffer.getRawPtr(), buffer.getMaxWritePos(), getTxDeadline(),
                            blocking_deadline, transfer_type, dst_node_id);
    }
}

#if UAVCAN_SUPPORT_CANFD
int GenericPublisherBase::genericPublishCanFd(const void* message, EncodeFunction encode,
                                              StaticTransferBufferImpl& buffer, TransferType transfer_type,
                                              NodeID dst_node_id, TransferID* tid, MonotonicTime blocking_deadline,
                                              uint8_t fd_mask)
{
    // One transfer ID for both formats: each bus sees the transfer once, in the format its interface runs
    TransferID this_tid;
    if (tid)
    {
        this_tid = *tid;
    }
    else
    {
        const int res = sender_.allocateTransferID(getTxDeadline(), transfer_type, dst_node_id, this_tid);
        if (res < 0)
        {
            return res;
        }
    }

    const uint8_t existing = uint8_t((1U << node_.getDispatcher().getCanIOManager().getNumIfaces()) - 1U);
    const uint8_t classic_mask = uint8_t(sender_.getIfaceMask() & existing & ~fd_mask);
    int classic_res = 0;

    if (classic_mask != 0)
    {
        classic_res = encode(message, buffer, TailArrayOptEnabled);
        if (classic_res >= 0)
        {
            classic_res = sender_.send(buffer.getRawPtr(), buffer.getMaxWritePos(), getTxDeadline(), blocking_deadline,
                                       transfer_type, dst_node_id, this_tid, classic_mask, false);
        }
        buffer.reset();
    }

    // CAN FD transfers carry every array length, the last one included
    int fd_res = encode(message, buffer, TailArrayOptDisabled);
    if (fd_res >= 0)
    {
        fd_res = sender_.send(buffer.getRawPtr(), buffer.getMaxWritePos(), getTxDeadline(), blocking_deadline,
                              transfer_type, dst_node_id, this_tid, fd_mask, true);
    }

    if (classic_res < 0)
    {
        return classic_res;
    }
    return (fd_res < 0) ? fd_res : (classic_res + fd_res);
}
#endif

void GenericPublisherBase::setTxTimeout(MonotonicDuration tx_timeout)
{
    tx_timeout = max(tx_timeout, getMinTxTimeout());
    tx_timeout = min(tx_timeout, getMaxTxTimeout());
    tx_timeout_ = tx_timeout;
}

}
