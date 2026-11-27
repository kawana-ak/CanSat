#pragma once
#include <string>
#include <functional>
#include <thread>
#include <atomic>
#include <mutex>

namespace hardware_uart {

class Uart {
public:
    // コールバック関数の型定義
    using RxHandler = std::function<void(const std::string&)>;

    // コンストラクタ
    Uart(const std::string& device, int baud_rate);
    
    // デストラクタ
    ~Uart();

    // 受信ハンドラの登録
    void set_rx_handler(RxHandler handler);

    // 文字列・バイナリの送信
    void puts(const std::string& data);

private:
    int m_fd;
    RxHandler m_handler;
    std::mutex m_handler_mutex;
    
    std::thread m_rx_thread;
    std::atomic<bool> m_running;

    void rx_thread_func();
    int get_baud_constant(int baud_rate);
};

} // namespace hardware_uart
