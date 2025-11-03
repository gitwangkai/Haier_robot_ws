#include <mutex>
#include <condition_variable>
#include <chrono>
#include <atomic>


class ThreadWaker {
public:
    ThreadWaker() = default;
    ~ThreadWaker() = default;

    // 禁止拷贝构造和赋值操作
    ThreadWaker(const ThreadWaker&) = delete;
    ThreadWaker& operator=(const ThreadWaker&) = delete;

    // 阻塞当前线程，直到被唤醒
    void wait() {
        std::unique_lock<std::mutex> lock(m_mutex);
        // 使用while循环防止虚假唤醒
        while (!m_should_wake) {
            m_cv.wait(lock);
        }
        // 重置唤醒标志，确保每次唤醒都是单次有效
        m_should_wake = false;
    }

    // 阻塞当前线程，直到被唤醒或超时
    // 参数：timeout_ms - 超时时间(毫秒)
    // 返回值：true-被唤醒，false-超时
    bool wait_for(int timeout_ms) {
        std::unique_lock<std::mutex> lock(m_mutex);
        // 等待指定时间或被唤醒
        auto status = m_cv.wait_for(lock, std::chrono::milliseconds(timeout_ms),
            [this]() { return m_should_wake; });
        
        if (status) {
            // 被唤醒，重置标志
            m_should_wake = false;
        }
        return status;
    }

    // 唤醒一个等待的线程
    void wake_one() {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_should_wake = true;
        m_cv.notify_one();
    }

    // 唤醒所有等待的线程
    void wake_all() {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_should_wake = true;
        m_cv.notify_all();
    }

private:
    mutable std::mutex m_mutex;               // 互斥锁
    std::condition_variable m_cv;             // 条件变量
    bool m_should_wake = false;               // 唤醒标志
};
