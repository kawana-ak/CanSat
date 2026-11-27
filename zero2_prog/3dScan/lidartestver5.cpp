#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>
#include <math.h>
#include <sys/time.h>
#include <time.h>
#include <signal.h>
#include <atomic>
#include <thread>
#include <chrono>
#include <pigpio.h>
#include "hardware_uart.hpp"

std::atomic<float> current_pitch(0.0f);
std::atomic<bool> is_running(true);
const int SERVO_PIN = 17;

// 正面とするサーボの物理角度を130度に設定
const float SERVO_FRONT_ANGLE = 130.0f;
const float SCAN_AMPLITUDE = 30.0f;      // 130度を中心に ±30度 (100度〜160度)
const float ANGLE_STEP = 0.15f;          // 1回あたりのステップ量
const int SERVO_INTERVAL_MS = 20;        // 更新間隔 (20ms)

uint8_t raw_buf[4096];
int buf_idx = 0;
FILE* log_file = NULL;

void handle_sigint(int sig) {
    is_running = false;
}

long long get_current_time_ms() {
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return (((long long)tv.tv_sec) * 1000) + (tv.tv_usec / 1000);
}

void servo_loop() {
    float servo_angle = SERVO_FRONT_ANGLE;
    int servo_direction = 1;
    
    float min_angle = SERVO_FRONT_ANGLE - SCAN_AMPLITUDE;
    float max_angle = SERVO_FRONT_ANGLE + SCAN_AMPLITUDE;
    
    auto last_update = std::chrono::steady_clock::now();
    
    while (is_running) {
        auto now = std::chrono::steady_clock::now();
        auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_update).count();
        
        if (elapsed_ms >= SERVO_INTERVAL_MS) {
            servo_angle += (float)servo_direction * ANGLE_STEP;
            
            if (servo_angle >= max_angle) {
                servo_angle = max_angle;
                servo_direction = -1;
            } else if (servo_angle <= min_angle) {
                servo_angle = min_angle;
                servo_direction = 1;
            }
            
            // パルス幅変換 (0度=1000us, 180度=2000us)
            int pulse_width = 1000 + (int)((servo_angle / 180.0f) * 1000.0f);
            gpioServo(SERVO_PIN, pulse_width);
            
            // 130度を正面(0度)とした相対角度を記録
            current_pitch.store(servo_angle - SERVO_FRONT_ANGLE);
            
            last_update = now;
        }
        
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
}

void process_lidar_packet(uint8_t *pkt, int len) {
    if (pkt[3] < 2) return;
    int record_count = pkt[3];
    
    float fsa = ((pkt[4] >> 1) + (pkt[5] << 7)) / 64.0f;
    float lsa = ((pkt[6] >> 1) + (pkt[7] << 7)) / 64.0f;
    float diff = lsa - fsa;
    if (diff < 0) diff += 360.0f;
    float step = diff / (float)(record_count - 1);
    
    float pitch = current_pitch.load();
    long long timestamp = get_current_time_ms();
    
    for (int i = 0; i < record_count; i++) {
        int off = 10 + i * 3;
        uint16_t dist_mm = ((pkt[off + 1] >> 2) | (pkt[off + 2] << 6));
        
        if (dist_mm > 0) {
            float lidar_angle = fsa + (step * (float)i);
            if (lidar_angle >= 360.0f) lidar_angle -= 360.0f;
            
            if (is_running && log_file) {
                fprintf(log_file, "%lld,%.2f,%.2f,%d\n", 
                        timestamp, pitch, lidar_angle, dist_mm);
            }
        }
    }
}

void rx_callback(const std::string& data) {
    for (size_t i = 0; i < data.size(); i++) {
        if (buf_idx >= 4000) buf_idx = 0;
        raw_buf[buf_idx++] = (uint8_t)data[i];
    }
    while (buf_idx >= 10) {
        int header_idx = -1;
        for (int i = 0; i < buf_idx - 1; i++) {
            if (raw_buf[i] == 0xAA && raw_buf[i+1] == 0x55) {
                header_idx = i;
                break;
            }
        }
        if (header_idx == -1) { buf_idx = 0; break; }
        if (header_idx > 0) {
            memmove(raw_buf, &raw_buf[header_idx], buf_idx - header_idx);
            buf_idx -= header_idx;
        }
        uint8_t record_count = raw_buf[3];
        int packet_len = 10 + record_count * 3;
        if (buf_idx < packet_len) break; 
        
        process_lidar_packet(raw_buf, packet_len);
        
        memmove(raw_buf, &raw_buf[packet_len], buf_idx - packet_len);
        buf_idx -= packet_len;
    }
}

int main(int argc, char* argv[]) {
    int cfg = gpioCfgGetInternals();
    cfg |= PI_CFG_NOSIGHANDLER;
    gpioCfgSetInternals(cfg);

    signal(SIGINT, handle_sigint);

    int ret = gpioInitialise();
    printf("gpioInitialise() returned %d\n", ret);
    if (ret < 0) {
	    fprintf(stderr, "[Error] pigpio initialisation failed.\n");
	    return 1;
    }

    time_t now = time(NULL);
    struct tm *t = localtime(&now);
    char filename[256];
    sprintf(filename, "lidar_log_%04d-%02d-%02d_%02d-%02d-%02d.csv",
            t->tm_year + 1900, t->tm_mon + 1, t->tm_mday,
            t->tm_hour, t->tm_min, t->tm_sec);

    log_file = fopen(filename, "w");
    if (!log_file) {
        fprintf(stderr, "[Error] Cannot open %s for writing\n", filename);
        gpioTerminate();
        return 1;
    }

    fprintf(log_file, "timestamp,servo_angle,lidar_angle,distance\n");
    printf("Logging to %s. Front: 130 deg. Scanning for 15 seconds...\n", filename);

    std::thread servo_th(servo_loop);

    {
        hardware_uart::Uart lidar("/dev/serial0", 230400);
        lidar.set_rx_handler(rx_callback);

        sleep(2); 

        char start_cmd[] = {(char)0xA5, (char)0x60};
        lidar.puts(std::string(start_cmd, 2));

        auto start_time = std::chrono::steady_clock::now();
        while (is_running) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            if (log_file) fflush(log_file);

            auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(
                std::chrono::steady_clock::now() - start_time
            ).count();

            if (elapsed >= 15) {
                printf("\n15 seconds elapsed. Saving and stopping...\n");
                is_running = false;
            }
        }
    } 

    servo_th.join();
    if (log_file) {
        fclose(log_file);
        log_file = NULL;
    }
    gpioTerminate();
    
    printf("Done. File saved successfully.\n");
    return 0;
}
