#include <iostream>
#include <fstream>
#include <sstream>
#include <algorithm>
#include <vector>
#include <string>
#include <numeric>
#include <chrono>
#include <thread>
#include <opencv2/core/core.hpp>
#include <opencv2/opencv.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <inttypes.h>
#include <unistd.h>
#include <stdio.h>
#include <sys/types.h>
#include <dirent.h>
#include <fcntl.h>
#include <linux/joystick.h>
#include "kcftracker.hpp"
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <common/mavlink.h>

// Joystick globals
int joy_fd = -1;
struct js_event js;

// MAVLink globals
int mavlink_socket = -1;
struct sockaddr_in mavlink_addr;

// ROI control
cv::Rect centerRoi;
int roiSize = 20;  // Starting size
bool roiVisible = false;
bool trackingActive = false;

// Time-based debouncing (no blocking!)
auto lastBtn0Time = std::chrono::steady_clock::now();
auto lastBtn1Time = std::chrono::steady_clock::now();
auto lastBtn2Time = std::chrono::steady_clock::now();
const int debounceMs = 250;  // 250ms debounce

bool initMAVLink(const char* ip = "127.0.0.1", int port = 14550)
{
    mavlink_socket = socket(AF_INET, SOCK_DGRAM, 0);
    if (mavlink_socket < 0) {
        std::cerr << "Error: Could not create MAVLink socket" << std::endl;
        return false;
    }
    
    memset(&mavlink_addr, 0, sizeof(mavlink_addr));
    mavlink_addr.sin_family = AF_INET;
    mavlink_addr.sin_port = htons(port);
    mavlink_addr.sin_addr.s_addr = inet_addr(ip);
    
    std::cout << "✓ MAVLink initialized: " << ip << ":" << port << std::endl;
    return true;
}

bool initJoystick(const char* device = "/dev/input/js0")
{
    joy_fd = open(device, O_RDONLY | O_NONBLOCK);
    if (joy_fd < 0) {
        std::cerr << "Error: Could not open joystick " << device << std::endl;
        return false;
    }
    std::cout << "✓ Joystick connected: " << device << std::endl;
    return true;
}

void sendHeartbeat()
{
    mavlink_message_t msg;
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    
    mavlink_msg_heartbeat_pack(
        1,                              // system_id
        MAV_COMP_ID_CAMERA,            // component_id
        &msg,
        MAV_TYPE_CAMERA,               // type
        MAV_AUTOPILOT_INVALID,         // autopilot
        MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, // base_mode
        0,                             // custom_mode
        MAV_STATE_ACTIVE               // system_status
    );
    
    int len = mavlink_msg_to_send_buffer(buf, &msg);
    sendto(mavlink_socket, buf, len, 0, 
           (struct sockaddr*)&mavlink_addr, sizeof(mavlink_addr));
}
void sendTrackingMAVLink(bool tracking, cv::Rect roi, int frameWidth, int frameHeight, uint64_t timestamp_us)
{
    mavlink_message_t msg;
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    
    if (tracking)
    {
        // ROI merkez koordinatları
        float center_x = roi.x + roi.width / 2.0f;
        float center_y = roi.y + roi.height / 2.0f;
        
        // Normalize et (-1 ile 1 arası, merkez = 0,0)
        // X: Sağ pozitif, Sol negatif
        // Y: Aşağı pozitif, Yukarı negatif (NED frame)
        float angle_x = (center_x - frameWidth / 2.0f) / (frameWidth / 2.0f);
        float angle_y = (center_y - frameHeight / 2.0f) / (frameHeight / 2.0f);
        
        // ROI boyutu (normalize)
        float size_x = (float)roi.width / frameWidth;
        float size_y = (float)roi.height / frameHeight;
        
        // LANDING_TARGET mesajı (MAV_FRAME_BODY_NED)
        mavlink_msg_landing_target_pack(
            1,                          // system_id
            1,                          // component_id
            &msg,
            timestamp_us,               // time_usec
            0,                          // target_num
            MAV_FRAME_BODY_NED,        // frame
            angle_x,                    // angle_x (radians, ama biz normalize kullanıyoruz)
            angle_y,                    // angle_y
            0.0f,                       // distance (bilinmiyor)
            size_x,                     // size_x
            size_y,                     // size_y
            0.0f,                       // x (position - bilinmiyor)
            0.0f,                       // y
            0.0f,                       // z
            NULL,                       // q (quaternion - yok)
            LANDING_TARGET_TYPE_VISION_OTHER,  // type
            1                           // position_valid (1 = tracking aktif)
        );
        
        // Debug output
        std::cout << "MAVLink TX: TRACKING | norm_x=" << angle_x 
                  << " norm_y=" << angle_y 
                  << " size=" << size_x << "x" << size_y << std::endl;
    }
    else
    {
        // Tracking yok - position_valid = 0
        mavlink_msg_landing_target_pack(
            1, 1, &msg,
            timestamp_us,
            0,
            MAV_FRAME_BODY_NED,
            0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
            0.0f, 0.0f, 0.0f, NULL,
            LANDING_TARGET_TYPE_VISION_OTHER,
            0  // position_valid = 0 (tracking yok)
        );
        
        std::cout << "MAVLink TX: NO TRACKING" << std::endl;
    }
    
    // Mesajı gönder
    int len = mavlink_msg_to_send_buffer(buf, &msg);
    sendto(mavlink_socket, buf, len, 0, 
           (struct sockaddr*)&mavlink_addr, sizeof(mavlink_addr));
}


void readJoystick(bool &button0, bool &button1, bool &button2)
{
    button0 = false;
    button1 = false;
    button2 = false;
    
    static int16_t last_axis4 = 0; 
    static int16_t last_axis5 = 0;
    static int16_t last_axis6 = 0;
    
    // Read only up to 10 events per frame to avoid blocking
    int eventCount = 0;
    while (eventCount < 10 && read(joy_fd, &js, sizeof(struct js_event)) > 0)
    {
        eventCount++;
        
     
        
        // Axis eventi
        if (js.type == JS_EVENT_AXIS)
        {
            // Axis 4 (ABS_RY) - ROI BÜYÜT (YENİ!)
            if (js.number == 4 && js.value > 1000 && last_axis4 <= 1000)
            {
                button1 = true;
                std::cout << "Axis 4 triggered - Increase ROI" << std::endl;
            }
            last_axis4 = js.value;
            
            // Axis 6 (ABS_THROTTLE) - ROI GÖSTER/GİZLE
            if (js.number == 6 && js.value > 1000 && last_axis6 <= 1000)
            {
                button0 = true;
                std::cout << "Axis 6 triggered - Show/Hide ROI" << std::endl;
            }
            last_axis6 = js.value;
            
            // Axis 5 (ABS_RZ) - TRACKING BAŞLAT/DURDUR
            if (js.number == 5 && js.value > 1000 && last_axis5 <= 1000)
            {
                button2 = true;
                std::cout << "Axis 5 triggered - Toggle Tracking" << std::endl;
            }
            last_axis5 = js.value;
        }
    }
}

void updateCenterRoi(int frameWidth, int frameHeight)
{
    int centerX = frameWidth / 2;
    int centerY = frameHeight / 2;
    
    centerRoi.x = centerX - roiSize / 2;
    centerRoi.y = centerY - roiSize / 2;
    centerRoi.width = roiSize;
    centerRoi.height = roiSize;
}

int main(int argc, char* argv[])
{
    std::string path;
    int camNum = -1;
    int rectTh = 100;
    float changePadding = 2.5f;

    path = "../data/track9.avi";

    if(argc>1)
        path = argv[1];

    if(path.length() == 1)
    {
        if(argc>1)
            camNum = std::stoi(argv[1]);
        else
            camNum = std::stoi(path);
    }

    if(argc>2)
        rectTh = std::stoi(argv[2]);

    if(argc>3)
        changePadding = std::stof(argv[3]);

    std::cout << "path: " << path << std::endl;
    std::cout << "rectTh: " << rectTh << std::endl;
    std::cout << "padding: " << changePadding << std::endl;

    // Initialize joystick
    if (!initJoystick()) {
        std::cerr << "Warning: Continuing without joystick" << std::endl;
    }
    
    //initialize MAVLINK
    if (!initMAVLink("127.0.0.1", 14550)) {
        std::cerr << "Warning: Continuing without MAVLink" << std::endl;
    }
    
    bool hog = true;
    bool fw = false;
    bool ms = true;
    bool lab = false;
    bool cn = false;
    bool gray = false;

    cv::Rect result;
    KCFTracker tracker(hog, fw, ms, lab, cn, gray, rectTh, changePadding);

    cv::Mat image;
    bool show_visualization = true;

    cv::VideoCapture cap;

    if(camNum == -1)
    {
        cap.open(path);
    }
    else
    {
        cap.open(camNum);
        cap.set(cv::CAP_PROP_FRAME_WIDTH, 1280);
        cap.set(cv::CAP_PROP_FRAME_HEIGHT, 720);
    }

    if(!cap.isOpened())
    {
        std::cout << "Error: Could not open video!" << std::endl;
        return -1;
    }

    int cc = 0;
    double totalElap = 0.0;

    std::cout << "\n=== JOYSTICK CONTROLS ===" << std::endl;
    std::cout << "Button 0 (A): Show/Hide ROI (center, 20x20)" << std::endl;
    std::cout << "Button 1 (B): Increase ROI size (+10 pixels)" << std::endl;
    std::cout << "Button 2 (X): Start tracking with current ROI" << std::endl;
    std::cout << "Press 'R' to reset | 'Q' to quit\n" << std::endl;

    cv::namedWindow("KCF Tracker", cv::WINDOW_AUTOSIZE);
    
    // Frame rate limiting (30 FPS = 33.33ms per frame)
    const double targetFPS = 30.0;
    const auto targetFrameTime = std::chrono::milliseconds(static_cast<int>(1000.0 / targetFPS));
    auto frameStartTime = std::chrono::steady_clock::now();
    
    static auto lastHeartbeat = std::chrono::steady_clock::now(); //heartbeat
    
    while(true)
    {
        frameStartTime = std::chrono::steady_clock::now();
        
        auto now = std::chrono::steady_clock::now();
        if (std::chrono::duration_cast<std::chrono::seconds>(now - lastHeartbeat).count() >= 1)
        {
            sendHeartbeat();
            lastHeartbeat = now;
        }
    
        cap.read(image);

        if(image.empty())
            break;
            
        cv::resize(image, image, cv::Size(1280, 720));
        
        // GET DYNAMIC FRAME DIMENSIONS AFTER RESIZE
        int frameWidth = image.cols;
        int frameHeight = image.rows;
        
        // Read joystick
        bool btn0, btn1, btn2;
        readJoystick(btn0, btn1, btn2);

        // Button 0: Show/Hide ROI
        if (btn0 && !trackingActive)
        {
            auto now = std::chrono::steady_clock::now();
            auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - lastBtn0Time).count();
            
            if (elapsed > debounceMs)
            {
                if (!roiVisible) {
                    roiSize = 20;  // Reset to 20x20
                    roiVisible = true;
                    updateCenterRoi(frameWidth, frameHeight);
                    std::cout << "ROI visible: " << roiSize << "x" << roiSize << " (center)" << std::endl;
                } else {
                    roiVisible = false;
                    std::cout << "ROI hidden" << std::endl;
                }
                lastBtn0Time = now;
            }
        }

        // Button 1: Increase ROI size
        if (btn1 && roiVisible && !trackingActive)
        {
            auto now = std::chrono::steady_clock::now();
            auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - lastBtn1Time).count();
            
            if (elapsed > debounceMs)
            {
                roiSize += 10;
                if (roiSize > 200) roiSize = 200;  // Max limit
                updateCenterRoi(frameWidth, frameHeight);
                std::cout << "ROI size: " << roiSize << "x" << roiSize << std::endl;
                lastBtn1Time = now;
            }
        }

        // Button 2: Toggle tracking
        if (btn2)
        {
            auto now = std::chrono::steady_clock::now();
            auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - lastBtn2Time).count();
            
            if (elapsed > debounceMs)
            {
                if (trackingActive)
                {
                    // Already tracking → Stop
                    trackingActive = false;
                    roiVisible = true;
                    std::cout << "\n✗ TRACKING STOPPED\n" << std::endl;
                }
                else if (roiVisible)
                {
                    // ROI visible → Start tracking
                    result = centerRoi;
                    tracker.init(result, image);
                    trackingActive = true;
                    roiVisible = false;
                    std::cout << "\n✓ TRACKING STARTED\n" << std::endl;
                }
                lastBtn2Time = now;
            }
        }

        // Update tracking
       if (trackingActive)
       {
           auto start = std::chrono::system_clock::now();
           result = tracker.update(image, result);
           auto end = std::chrono::system_clock::now();
           
           std::chrono::duration<double> elapsed_seconds = end - start;
           double elap = (double)elapsed_seconds.count() * 1000;
           totalElap += elap;
           cc++;
    
       // MAVLink mesajı gönder
       uint64_t timestamp_us = std::chrono::duration_cast<std::chrono::microseconds>(
           std::chrono::system_clock::now().time_since_epoch()
       ).count();
       sendTrackingMAVLink(true, result, frameWidth, frameHeight, timestamp_us);
       }
       
       else
       {
           // Tracking yok mesajı gönder (daha az sıklıkta)
           static int no_track_counter = 0;
           if (no_track_counter++ % 30 == 0) {  // Her 30 frame'de bir
               uint64_t timestamp_us = std::chrono::duration_cast<std::chrono::microseconds>(
                   std::chrono::system_clock::now().time_since_epoch()
               ).count();
               sendTrackingMAVLink(false, cv::Rect(), frameWidth, frameHeight, timestamp_us);
           }
       }

        // Visualization
        if (show_visualization)
        {
            cv::Mat display = image.clone();

            // Draw center crosshair
            int centerX = frameWidth / 2;
            int centerY = frameHeight / 2;
            cv::line(display, cv::Point(centerX - 15, centerY), 
                    cv::Point(centerX + 15, centerY), cv::Scalar(0, 255, 0), 1);
            cv::line(display, cv::Point(centerX, centerY - 15), 
                    cv::Point(centerX, centerY + 15), cv::Scalar(0, 255, 0), 1);

            // Draw ROI selection box (green)
            if (roiVisible && !trackingActive)
            {
                cv::rectangle(display, 
                            cv::Point(centerRoi.x, centerRoi.y),
                            cv::Point(centerRoi.x + centerRoi.width, 
                                     centerRoi.y + centerRoi.height),
                            cv::Scalar(0, 255, 0), 2);
                
                std::string sizeText = std::to_string(roiSize) + "x" + std::to_string(roiSize);
                cv::putText(display, sizeText, 
                           cv::Point(centerRoi.x, centerRoi.y - 10),
                           cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 0), 2);
            }

            // Draw tracking box (blue)
            if (trackingActive)
            {
                cv::rectangle(display, 
                            cv::Point(result.x, result.y),
                            cv::Point(result.x + result.width, result.y + result.height),
                            cv::Scalar(255, 0, 0), 2);
                
                cv::putText(display, "TRACKING", 
                           cv::Point(result.x, result.y - 10),
                           cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 0, 0), 2);
            }

            // Status text
            std::string status = trackingActive ? "TRACKING" : 
                                (roiVisible ? "ADJUSTING ROI" : "PRESS BTN0");
            cv::Scalar statusColor = trackingActive ? cv::Scalar(255, 0, 0) : 
                                    (roiVisible ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255));
            cv::putText(display, status, cv::Point(10, 30),
                       cv::FONT_HERSHEY_SIMPLEX, 0.7, statusColor, 2);

            cv::imshow("KCF Tracker", display);

            char key = cv::waitKey(1);  // Reduced from 33ms to 1ms for better responsiveness

            if (key == 'r' || key == 'R')
            {
                trackingActive = false;
                roiVisible = false;
                roiSize = 20;
                std::cout << "\n=== RESET ===" << std::endl;
            }

            if (key == 27 || key == 'q' || key == 'Q')
                break;
        }
        
        // Frame rate limiting - sleep for remaining time to achieve target FPS
        auto frameEndTime = std::chrono::steady_clock::now();
        auto frameElapsed = std::chrono::duration_cast<std::chrono::milliseconds>(frameEndTime - frameStartTime);
        auto sleepTime = targetFrameTime - frameElapsed;
        
        if (sleepTime.count() > 0)
        {
            std::this_thread::sleep_for(sleepTime);
        }
    }

    if (cc > 0)
        std::cout << "\nAverage processing time: " << (double)totalElap/cc << " ms" << std::endl;

    if (mavlink_socket >= 0)
        close(mavlink_socket);

    if (joy_fd >= 0)
        close(joy_fd);

    cv::destroyAllWindows();

    return 0;
}
