#include "hardware_uart.hpp"
#include <stdio.h>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <cstring>

namespace hardware_uart {

Uart::Uart(const std::string& device, int baud_rate) 
    : m_fd(-1), m_running(false) {
    
    m_fd = open(device.c_str(), O_RDWR | O_NOCTTY | O_NDELAY);
    if (m_fd < 0) {
        fprintf(stderr, "[Error] Cannot open %s\n", device.c_str());
        return;
    }

    struct termios options;
    tcgetattr(m_fd, &options);

    int speed = get_baud_constant(baud_rate);
    cfsetispeed(&options, speed);
    cfsetospeed(&options, speed);

    cfmakeraw(&options);
    options.c_cflag |= (CS8 | CREAD | CLOCAL);
    options.c_cflag &= ~PARENB;
    options.c_cflag &= ~CSTOPB;

    options.c_cc[VMIN] = 0;
    options.c_cc[VTIME] = 1;

    tcsetattr(m_fd, TCSANOW, &options);

    m_running = true;
    m_rx_thread = std::thread(&Uart::rx_thread_func, this);
}

Uart::~Uart() {
    if (m_running) {
        m_running = false;
        if (m_rx_thread.joinable()) {
            m_rx_thread.join();
        }
    }
    if (m_fd >= 0) {
        close(m_fd);
    }
}

void Uart::set_rx_handler(RxHandler handler) {
    std::lock_guard<std::mutex> lock(m_handler_mutex);
    m_handler = handler;
}

void Uart::puts(const std::string& data) {
    if (m_fd >= 0) {
        write(m_fd, data.c_str(), data.size());
    }
}

void Uart::rx_thread_func() {
    char buffer[256];

    while (m_running) {
        if (m_fd < 0) break;

        // バイナリデータとして受信するため \0 を付加しない
        ssize_t length = read(m_fd, buffer, sizeof(buffer));
        
        if (length > 0) {
            // 受信した長さの分だけstd::stringに詰めて渡す（バイナリセーフ）
            std::string raw_data(buffer, length);
            
            std::lock_guard<std::mutex> lock(m_handler_mutex);
            if (m_handler) {
                m_handler(raw_data);
            }
        }
    }
}

int Uart::get_baud_constant(int baud_rate) {
    switch (baud_rate) {
        case 9600:   return B9600;
        case 19200:  return B19200;
        case 38400:  return B38400;
        case 57600:  return B57600;
        case 115200: return B115200;
        case 230400: return B230400; // LiDAR用に230400を追加
        default:     return B115200;
    }
}

} // namespace hardware_uart
