#pragma once
#include <atomic>
#include "PackageList.h"

namespace tanway {
//该类实现一个线程安全队列，用于存放网络部分接收到的udp包，当需要写入二进制文件时，从该队列中获取udp并写入
class RecordQueue
{
private:
    std::queue<UDPPackage::Ptr> m_queue;
    std::mutex m_mutex;
    std::atomic<bool> m_running{true};
public:
    RecordQueue() = default;
    ~RecordQueue(){};
    void PushRecordPackage(UDPPackage::Ptr udpPackage);
    bool TryDequeuePackage(std::vector<UDPPackage::Ptr >& udpPackages, size_t maxCount);

};


}