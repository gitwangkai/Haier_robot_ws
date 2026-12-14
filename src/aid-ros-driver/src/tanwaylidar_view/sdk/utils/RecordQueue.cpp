#include "RecordQueue.h"
namespace tanway { 
// 线程安全的向队列中存放network中接收到的数据
void RecordQueue::PushRecordPackage(UDPPackage::Ptr udpPackage)
{   
    // if(!m_running.load(std::memory_order_acquire)) //memory_order_acquire保证后续操作不重排到前面，性能优于 seq_cst
    //     return;
    std::lock_guard<std::mutex> lock(m_mutex);
    m_queue.push(std::move(udpPackage));
}


// 攒够一定数量的udp包后，统一拷贝到vector中
bool RecordQueue::TryDequeuePackage(std::vector<UDPPackage::Ptr >& udpPackages, size_t maxCount)
{
    // if(!m_running.load(std::memory_order_acquire)) 
    //     return false;
    
    std::lock_guard<std::mutex> lock(m_mutex);
    if(m_queue.empty())
        return false;
    size_t count = 0;
    while(!m_queue.empty() && count < maxCount)
    {
        udpPackages.push_back(std::move(m_queue.front()));
        m_queue.pop();
        count++;
    }
    return count > 0;
}


}
