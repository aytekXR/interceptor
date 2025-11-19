#include <iostream>
#include <vector>
#include <string>
#include <chrono>
#include <thread>
#include <mutex>
#include <atomic>

#include <opencv2/core/core.hpp>
#include <opencv2/opencv.hpp>
#include <opencv2/highgui/highgui.hpp>

#include <unistd.h>
#include <stdio.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include <termios.h>

#include "kcftracker.hpp"
#include <common/mavlink.h>

// =================== GLOBALS ===================

// Frame buffer (RTSP thread -> main loop)
cv::Mat currentFrame;
std::mutex frameMutex;
std::atomic<bool> newFrameAvailable{false};
std::atomic<bool> keepRunning{true};

// ROI / Tracking state
cv::Rect centerRoi;
int roiSize = 80;
bool roiVisible = false;
bool trackingActive = false;

// Debounce
auto lastBtn0Time = std::chrono::steady_clock::now();
auto lastBtn1Time = std::chrono::steady_clock::now();
auto lastBtn2Time = std::chrono::steady_clock::now();
const int debounceMs = 30;

// MAVLink UDP (tracking + heartbeat)
int mavlink_udp_socket = -1;
struct sockaddr_in mavlink_udp_addr;

// MAVLink Serial (RC okuma)
int mavlink_serial_fd = -1;

// RC values (1–18)
uint16_t rc_values[18] = {0};
std::mutex rcMutex;

// ================ UTILS ================

void updateCenterRoi(int frameWidth, int frameHeight)
{
    int cx = frameWidth / 2;
    int cy = frameHeight / 2;
    int half = roiSize / 2;
    centerRoi.x = std::max(0, cx - half);
    centerRoi.y = std::max(0, cy - half);
    centerRoi.width  = std::min(roiSize, frameWidth  - centerRoi.x);
    centerRoi.height = std::min(roiSize, frameHeight - centerRoi.y);
}

// ============ MAVLink - UDP (TX) ============

bool initMAVLinkUDP(const std::string& ip = "127.0.0.1", int port = 14550)
{
    mavlink_udp_socket = socket(AF_INET, SOCK_DGRAM, 0);
    if (mavlink_udp_socket < 0) {
        std::cerr << "Error: Could not create MAVLink UDP socket\n";
        return false;
    }

    memset(&mavlink_udp_addr, 0, sizeof(mavlink_udp_addr));
    mavlink_udp_addr.sin_family = AF_INET;
    mavlink_udp_addr.sin_port = htons(port);
    if (inet_aton(ip.c_str(), &mavlink_udp_addr.sin_addr) == 0) {
        std::cerr << "Error: Invalid MAVLink UDP IP: " << ip << "\n";
        return false;
    }

    std::cout << "✓ MAVLink UDP initialized -> " << ip << ":" << port << "\n";
    return true;
}

void sendHeartbeat()
{
    if (mavlink_udp_socket < 0) return;

    mavlink_message_t msg;
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];

    mavlink_msg_heartbeat_pack(
        1,
        MAV_COMP_ID_CAMERA,
        &msg,
        MAV_TYPE_CAMERA,
        MAV_AUTOPILOT_INVALID,
        MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        0,
        MAV_STATE_ACTIVE
    );

    int len = mavlink_msg_to_send_buffer(buf, &msg);
    sendto(mavlink_udp_socket, buf, len, 0,
           (struct sockaddr*)&mavlink_udp_addr, sizeof(mavlink_udp_addr));
}

void sendTrackingMAVLink(bool tracking,
                         const cv::Rect& roi,
                         int frameWidth,
                         int frameHeight,
                         uint64_t timestamp_us)
{
    if (mavlink_udp_socket < 0) return;

    mavlink_message_t msg;
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];

    if (tracking)
    {
        float center_x = roi.x + roi.width  / 2.0f;
        float center_y = roi.y + roi.height / 2.0f;

        float angle_x = (center_x - frameWidth  / 2.0f) / (frameWidth  / 2.0f);
        float angle_y = (center_y - frameHeight / 2.0f) / (frameHeight / 2.0f);

        float size_x = (float)roi.width  / frameWidth;
        float size_y = (float)roi.height / frameHeight;

        mavlink_msg_landing_target_pack(
            1, 1, &msg,
            timestamp_us,
            0,
            MAV_FRAME_BODY_NED,
            angle_x,
            angle_y,
            0.0f,
            size_x,
            size_y,
            0.0f, 0.0f, 0.0f, NULL,
            LANDING_TARGET_TYPE_VISION_OTHER,
            1
        );

        std::cout << "MAVLink TX: TRACKING | norm_x=" << angle_x
                  << " norm_y=" << angle_y
                  << " size=" << size_x << "x" << size_y << std::endl;
    }
    else
    {
        mavlink_msg_landing_target_pack(
            1, 1, &msg,
            timestamp_us,
            0,
            MAV_FRAME_BODY_NED,
            0.0f, 0.0f, 0.0f,
            0.0f, 0.0f,
            0.0f, 0.0f, 0.0f, NULL,
            LANDING_TARGET_TYPE_VISION_OTHER,
            0
        );
    }

    int len = mavlink_msg_to_send_buffer(buf, &msg);
    sendto(mavlink_udp_socket, buf, len, 0,
           (struct sockaddr*)&mavlink_udp_addr, sizeof(mavlink_udp_addr));
}

// ============ MAVLink - Serial (RX, RC) ============

bool initMAVLinkSerial(const std::string& device = "/dev/ttyACM0", int baudrate = 115200)
{
    mavlink_serial_fd = open(device.c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK);
    if (mavlink_serial_fd < 0) {
        std::cerr << "Error: Could not open MAVLink serial device " << device << "\n";
        return false;
    }

    struct termios tty;
    memset(&tty, 0, sizeof(tty));
    if (tcgetattr(mavlink_serial_fd, &tty) != 0) {
        std::cerr << "Error: tcgetattr() failed\n";
        return false;
    }

    cfmakeraw(&tty);

    speed_t spd = B115200;
    if (baudrate == 57600)  spd = B57600;
    if (baudrate == 230400) spd = B230400;

    cfsetispeed(&tty, spd);
    cfsetospeed(&tty, spd);

    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;

    tty.c_cc[VMIN]  = 0;
    tty.c_cc[VTIME] = 1; // 0.1 s timeout

    if (tcsetattr(mavlink_serial_fd, TCSANOW, &tty) != 0) {
        std::cerr << "Error: tcsetattr() failed\n";
        return false;
    }

    std::cout << "✓ MAVLink Serial initialized -> " << device
              << " @ " << baudrate << " baud\n";
    return true;
}

void mavlinkRcThread()
{
    mavlink_message_t msg;
    mavlink_status_t status;

    uint8_t buf[1024];

    while (keepRunning.load()) {
        int n = read(mavlink_serial_fd, buf, sizeof(buf));
        if (n <= 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            continue;
        }

        for (int i = 0; i < n; ++i) {
            if (mavlink_parse_char(MAVLINK_COMM_0, buf[i], &msg, &status)) {
                uint8_t mtype = msg.msgid;

                if (mtype == MAVLINK_MSG_ID_RC_CHANNELS) {
                    mavlink_rc_channels_t rc;
                    mavlink_msg_rc_channels_decode(&msg, &rc);
                    std::lock_guard<std::mutex> lock(rcMutex);
                    rc_values[0]  = rc.chan1_raw;
                    rc_values[1]  = rc.chan2_raw;
                    rc_values[2]  = rc.chan3_raw;
                    rc_values[3]  = rc.chan4_raw;
                    rc_values[4]  = rc.chan5_raw;
                    rc_values[5]  = rc.chan6_raw;
                    rc_values[6]  = rc.chan7_raw;
                    rc_values[7]  = rc.chan8_raw;
                    rc_values[8]  = rc.chan9_raw;
                    rc_values[9]  = rc.chan10_raw;
                    rc_values[10] = rc.chan11_raw;
                    rc_values[11] = rc.chan12_raw;
                    rc_values[12] = rc.chan13_raw;
                    rc_values[13] = rc.chan14_raw;
                    rc_values[14] = rc.chan15_raw;
                    rc_values[15] = rc.chan16_raw;

                    static auto lastRcTime = std::chrono::steady_clock::now();
                    auto now = std::chrono::steady_clock::now();
                    auto dt  = std::chrono::duration_cast<std::chrono::milliseconds>(now - lastRcTime).count();
                    lastRcTime = now;

                    if (dt > 0) {
                    std::cout << "[RC RATE] dt=" << dt << " ms" << std::endl;
                    }
                

                }
                

                else if (mtype == MAVLINK_MSG_ID_RC_CHANNELS_RAW) {
                    mavlink_rc_channels_raw_t rc;
                    mavlink_msg_rc_channels_raw_decode(&msg, &rc);
                    std::lock_guard<std::mutex> lock(rcMutex);
                    rc_values[0] = rc.chan1_raw;
                    rc_values[1] = rc.chan2_raw;
                    rc_values[2] = rc.chan3_raw;
                    rc_values[3] = rc.chan4_raw;
                    rc_values[4] = rc.chan5_raw;
                    rc_values[5] = rc.chan6_raw;
                    rc_values[6] = rc.chan7_raw;
                    rc_values[7] = rc.chan8_raw;
                }
 //               else if (mtype == MAVLINK_MSG_ID_RC_CHANNELS2) {
   //                 mavlink_rc_channels2_t rc2;
     //               mavlink_msg_rc_channels2_decode(&msg, &rc2);
       //             std::lock_guard<std::mutex> lock(rcMutex);
         //           rc_values[16] = rc2.chan17_raw;
           //         rc_values[17] = rc2.chan18_raw;
             //   }
            }
        }
    }
}

// ============ RC -> "button" mapping (senin CH5/12/13 eşiklerinle) ============

void readRcAsButtons(bool &btn_roi_toggle, bool &btn_roi_resize, bool &btn_track,
                     int &resizeDirection /* -1: küçült, +1: büyüt, 0: yok */)
{
    btn_roi_toggle = false;
    btn_roi_resize = false;
    btn_track      = false;
    resizeDirection = 0;

    uint16_t ch5, ch12, ch13;
    {
        std::lock_guard<std::mutex> lock(rcMutex);
        ch5  = rc_values[4];   // CH5
        ch12 = rc_values[12];  // CH12
        ch13 = rc_values[11];  // CH13
    }

    // DEBUG: RC değerlerini periyodik yazdır
    static auto lastPrint = std::chrono::steady_clock::now();
    auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration_cast<std::chrono::milliseconds>(now - lastPrint).count() > 500) {
        std::cout << "[RC DEBUG] ch5=" << ch5
                  << "  ch12=" << ch12
                  << "  ch13=" << ch13 << std::endl;
        lastPrint = now;
    }

    // --- CH13: ROI aç / kapat ---
    static bool last_roi_state = false;
    bool roi_state = last_roi_state;

    // Senin verdiğin eşikler:
    // ch13 < 1350 -> aç
    // ch13 > 1600 -> kapat
    if (ch13 < 1350)      roi_state = true;
    else if (ch13 > 1600) roi_state = false;

    if (roi_state != last_roi_state) {
        btn_roi_toggle = true; // joystickteki btn0 gibi
    }
    last_roi_state = roi_state;

    // --- CH12: box küçült / büyüt ---
    static uint16_t last_ch12 = 1500;
    // ch12 < 1330 -> küçült
    if (ch12 < 1330 && last_ch12 >= 1330) {
        btn_roi_resize = true;
        resizeDirection = -1;
    }
    // ch12 > 1650 -> büyüt
    else if (ch12 > 1650 && last_ch12 <= 1650) {
        btn_roi_resize = true;
        resizeDirection = +1;
    }
    last_ch12 = ch12;

    // --- CH5: tracker start/stop (3 pozisyon) ---
    static uint16_t last_ch5 = 1500;
    // 1045 ~ low, 1495 mid, 1945 high
    // Biraz marj: <1300 => low, >1700 => high
    if (ch5 > 1700 && last_ch5 <= 1700) {
        btn_track = true;  // high -> START
    }
    else if (ch5 < 1300 && last_ch5 >= 1300) {
        btn_track = true;  // low -> STOP
    }
    last_ch5 = ch5;
}

// ============ RTSP Capture Thread ============

void rtspCaptureThread(const std::string& rtspUrl)
{
    cv::VideoCapture cap;

    // İstersen CAP_FFMPEG ekleyebilirsin:
    // cv::VideoCapture cap(rtspUrl, cv::CAP_FFMPEG);
    cap.open(rtspUrl);

    if (!cap.isOpened()) {
        std::cerr << "Error: Could not open RTSP stream: " << rtspUrl << "\n";
        keepRunning = false;
        return;
    }

    std::cout << "✓ RTSP stream opened: " << rtspUrl << "\n";

    while (keepRunning.load()) {
        cv::Mat frame;
        if (!cap.read(frame)) {
            std::cerr << "Warning: Failed to read frame from RTSP\n";
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            continue;
        }

        if (frame.empty()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            continue;
        }

        {
            std::lock_guard<std::mutex> lock(frameMutex);
            currentFrame = frame.clone();
            newFrameAvailable = true;
        }
    }
}

// ===================== MAIN =====================

int main(int argc, char* argv[])
{
    std::string rtspUrl = "rtsp://192.168.144.25:8554/live";
    std::string serialDev = "/dev/ttyACM0";
    int serialBaud = 115200;
    std::string mavUdpIp = "127.0.0.1";
    int mavUdpPort = 14550;

    // Basit arg parser (isteğe bağlı)
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if ((arg == "--rtsp" || arg == "-r") && i + 1 < argc) {
            rtspUrl = argv[++i];
        } else if (arg == "--serial" && i + 1 < argc) {
            serialDev = argv[++i];
        } else if (arg == "--baud" && i + 1 < argc) {
            serialBaud = std::stoi(argv[++i]);
        } else if (arg == "--mav-ip" && i + 1 < argc) {
            mavUdpIp = argv[++i];
        } else if (arg == "--mav-port" && i + 1 < argc) {
            mavUdpPort = std::stoi(argv[++i]);
        }
    }

    std::cout << "\n=== RTSP + MAVLink KCF TRACKER ===\n";
    std::cout << "RTSP:     " << rtspUrl    << "\n";
    std::cout << "Serial:   " << serialDev  << " @" << serialBaud << "\n";
    std::cout << "MAVLink UDP: " << mavUdpIp << ":" << mavUdpPort << "\n\n";

    // MAVLink init
    if (!initMAVLinkUDP(mavUdpIp, mavUdpPort)) {
        std::cerr << "Warning: MAVLink UDP init failed, tracking data not sent\n";
    }
    if (!initMAVLinkSerial(serialDev, serialBaud)) {
        std::cerr << "Warning: MAVLink serial init failed, RC okunamayacak!\n";
    }

    // RTSP thread
    std::thread capThread(rtspCaptureThread, rtspUrl);

    // RC thread
    std::thread rcThread;
    if (mavlink_serial_fd >= 0) {
        rcThread = std::thread(mavlinkRcThread);
    }

    // KCF Tracker setup (senin eski parametrelerin)
    bool hog = true;
    bool fw = false;
    bool ms = true;
    bool lab = false;
    bool cn = false;
    bool gray = false;
    int rectTh = 100;
    float changePadding = 2.5f;

    cv::Rect result;
    KCFTracker tracker(hog, fw, ms, lab, cn, gray, rectTh, changePadding);

    bool show_visualization = true;
    int cc = 0;
    double totalElap = 0.0;

    std::cout << "\n=== RC CONTROLS (MK15) ===\n";
    std::cout << "CH13 <1350 : Center box AÇ\n";
    std::cout << "CH13 >1600 : Center box KAPAT\n";
    std::cout << "CH12 <1330 : Box KÜÇÜLT (step -10)\n";
    std::cout << "CH12 >1650 : Box BÜYÜT  (step +10)\n";
    std::cout << "CH5 low (~1045)  : TRACKER DUR\n";
    std::cout << "CH5 high (~1945) : TRACKER BAŞLAT\n";
    std::cout << "Klavye: 'R' reset, 'Q' çıkış\n\n";

    cv::namedWindow("RTSP KCF Tracker", cv::WINDOW_AUTOSIZE);

    const double targetFPS = 30.0;
    const auto targetFrameTime =
        std::chrono::milliseconds(static_cast<int>(1000.0 / targetFPS));

    auto lastHeartbeat = std::chrono::steady_clock::now();

    while (keepRunning.load()) {
        auto frameStartTime = std::chrono::steady_clock::now();

        // Heartbeat (1 Hz)
        auto now = std::chrono::steady_clock::now();
        if (std::chrono::duration_cast<std::chrono::seconds>(now - lastHeartbeat).count() >= 1) {
            sendHeartbeat();
            lastHeartbeat = now;
        }

        // Frame al
        cv::Mat image;
        {
            std::lock_guard<std::mutex> lock(frameMutex);
            if (!newFrameAvailable.load()) {
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
                continue;
            }
            image = currentFrame.clone();
            newFrameAvailable = false;
        }

        if (image.empty()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            continue;
        }

        int frameWidth  = image.cols;
        int frameHeight = image.rows;
        

        std::cout << "Frame size: " << frameWidth << "x" << frameHeight << std::endl;

        // VTX / MK15 için GStreamer çıkışı
        cv::VideoWriter vtxWriter;

        std::string vtxPipeline =
            "appsrc ! "
            "videoconvert ! "
            "video/x-raw,format=I420,width=" + std::to_string(frameWidth) +
            ",height=" + std::to_string(frameHeight) + " ! "
            "x264enc tune=zerolatency speed-preset=ultrafast bitrate=3000 key-int-max=30 ! "
            "rtph264pay pt=96 config-interval=1 ! "
            "udpsink host=192.168.144.11 port=5600 sync=false async=false";

        if (!vtxWriter.open(vtxPipeline, 0, 30.0,
                            cv::Size(frameWidth, frameHeight),
                            true)) {
            std::cerr << "!!! VTX VideoWriter açılmadı, sadece local pencere kullanılacak." << std::endl;
        } else {
            std::cout << "✓ VTX pipeline açıldı ve MK15'e stream gönderiliyor." << std::endl;
        }


        // RC -> buttonlar
        bool btn0, btn1, btn2;
        int resizeDir;
        readRcAsButtons(btn0, btn1, btn2, resizeDir);

        // Button 0 (CH13) : ROI aç/kapat (center box)
        if (btn0 && !trackingActive) {
            auto tnow = std::chrono::steady_clock::now();
            auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(tnow - lastBtn0Time).count();

            if (elapsed > debounceMs) {
                if (!roiVisible) {
                    roiSize = std::max(20, roiSize);
                    roiVisible = true;
                    updateCenterRoi(frameWidth, frameHeight);
                    std::cout << "ROI visible: " << roiSize << "x" << roiSize << " (center)\n";
                } else {
                    roiVisible = false;
                    std::cout << "ROI hidden\n";
                }
                lastBtn0Time = tnow;
            }
        }

        // Button 1 (CH12) : ROI boyut değişimi
        if (btn1 && roiVisible && !trackingActive) {
            auto tnow = std::chrono::steady_clock::now();
            auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(tnow - lastBtn1Time).count();

            if (elapsed > debounceMs) {
                if (resizeDir < 0) {
                    roiSize -= 10;
                    if (roiSize < 20) roiSize = 20;
                } else if (resizeDir > 0) {
                    roiSize += 10;
                    if (roiSize > 200) roiSize = 200;
                }
                updateCenterRoi(frameWidth, frameHeight);
                std::cout << "ROI size: " << roiSize << "x" << roiSize << "\n";
                lastBtn1Time = tnow;
            }
        }

        // Button 2 (CH5) : Tracker aç/kapat
        if (btn2) {
            auto tnow = std::chrono::steady_clock::now();
            auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(tnow - lastBtn2Time).count();

            if (elapsed > debounceMs) {
                if (trackingActive) {
                    trackingActive = false;
                    roiVisible = true;
                    std::cout << "\n✗ TRACKING STOPPED\n\n";
                } else if (roiVisible) {
                    result = centerRoi;
                    tracker.init(result, image);
                    trackingActive = true;
                    roiVisible = false;
                    std::cout << "\n✓ TRACKING STARTED\n\n";
                }
                lastBtn2Time = tnow;
            }
        }

        // Klavye kontrolü
        int key = cv::waitKey(1) & 0xFF;
        if (key == 'q' || key == 'Q') {
            std::cout << "Quit requested by keyboard\n";
            keepRunning = false;
        } else if (key == 'r' || key == 'R') {
            std::cout << "Reset requested\n";
            trackingActive = false;
            roiVisible = false;
        }

        // Tracking
        if (trackingActive) {
            auto t0 = std::chrono::high_resolution_clock::now();
            result = tracker.update(image);
            auto t1 = std::chrono::high_resolution_clock::now();
            double elapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count();
            totalElap += elapsedMs;
            cc++;

            uint64_t timestamp_us =
                std::chrono::duration_cast<std::chrono::microseconds>(
                    std::chrono::system_clock::now().time_since_epoch()
                ).count();

            sendTrackingMAVLink(true, result, frameWidth, frameHeight, timestamp_us);
        } else {
            static int no_track_counter = 0;
            if (no_track_counter++ % 30 == 0) {
                uint64_t timestamp_us =
                    std::chrono::duration_cast<std::chrono::microseconds>(
                        std::chrono::system_clock::now().time_since_epoch()
                    ).count();
                sendTrackingMAVLink(false, cv::Rect(), frameWidth, frameHeight, timestamp_us);
            }
        }

        // Görselleştirme
        if (show_visualization) {
            cv::Mat display = image.clone();

            int centerX = frameWidth / 2;
            int centerY = frameHeight / 2;
            cv::line(display, cv::Point(centerX - 15, centerY),
                     cv::Point(centerX + 15, centerY), cv::Scalar(0, 255, 0), 1);
            cv::line(display, cv::Point(centerX, centerY - 15),
                     cv::Point(centerX, centerY + 15), cv::Scalar(0, 255, 0), 1);

            if (roiVisible && !trackingActive) {
                cv::rectangle(display,
                              cv::Point(centerRoi.x, centerRoi.y),
                              cv::Point(centerRoi.x + centerRoi.width,
                                        centerRoi.y + centerRoi.height),
                              cv::Scalar(0, 255, 0), 2);

                std::string sizeText = std::to_string(roiSize) + "x" + std::to_string(roiSize);
                cv::putText(display, sizeText,
                            cv::Point(centerRoi.x, centerRoi.y - 10),
                            cv::FONT_HERSHEY_SIMPLEX, 0.5,
                            cv::Scalar(0, 255, 0), 2);
            }

            if (trackingActive) {
                cv::rectangle(display,
                              cv::Point(result.x, result.y),
                              cv::Point(result.x + result.width,
                                        result.y + result.height),
                              cv::Scalar(255, 0, 0), 2);
            }

            cv::imshow("RTSP KCF Tracker", display);
        }

        // Sabit FPS'e yakın kalmak için
        auto frameEndTime = std::chrono::steady_clock::now();
        auto frameElapsed = std::chrono::duration_cast<std::chrono::milliseconds>(frameEndTime - frameStartTime);
        if (frameElapsed < targetFrameTime) {
            std::this_thread::sleep_for(targetFrameTime - frameElapsed);
        }
    }

    // Cleanup
    keepRunning = false;

    if (capThread.joinable()) capThread.join();
    if (rcThread.joinable())  rcThread.join();

    if (mavlink_udp_socket >= 0) close(mavlink_udp_socket);
    if (mavlink_serial_fd >= 0)  close(mavlink_serial_fd);

    cv::destroyAllWindows();

    return 0;
}

