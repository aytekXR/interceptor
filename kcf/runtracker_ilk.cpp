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
#include <gz/transport.hh>
#include <gz/msgs.hh>

// Gazebo globals
gz::transport::Node gzNode;
cv::Mat currentFrame;
bool newFrameAvailable = false;
std::mutex frameMutex;

// Joystick globals
int joy_fd = -1;
struct js_event js;

// MAVLink globals
int mavlink_socket = -1;
struct sockaddr_in mavlink_addr;

// ROI control
cv::Rect centerRoi;
int roiSize = 20;
bool roiVisible = false;
bool trackingActive = false;

// Time-based debouncing
auto lastBtn0Time = std::chrono::steady_clock::now();
auto lastBtn1Time = std::chrono::steady_clock::now();
auto lastBtn2Time = std::chrono::steady_clock::now();
const int debounceMs = 250;

// Gazebo kamera callback
void onGazeboImage(const gz::msgs::Image &msg)
{
    std::lock_guard<std::mutex> lock(frameMutex);
    
    // Convert to OpenCV Mat
    int cvType = CV_8UC3;
    if (msg.pixel_format_type() == gz::msgs::PixelFormatType::RGB_INT8) {
        cvType = CV_8UC3;
    } else if (msg.pixel_format_type() == gz::msgs::PixelFormatType::L_INT8) {
        cvType = CV_8UC1;
    }
    
    cv::Mat image(msg.height(), msg.width(), cvType);
    memcpy(image.data, msg.data().c_str(), msg.data().size());
    
    if (msg.pixel_format_type() == gz::msgs::PixelFormatType::RGB_INT8) {
        cv::cvtColor(image, image, cv::COLOR_RGB2BGR);
    }
    
    currentFrame = image.clone();
    newFrameAvailable = true;
}

bool initGazeboCamera(const std::string& topic)
{
    if (!gzNode.Subscribe(topic, onGazeboImage)) {
        std::cerr << "Error: Could not subscribe to Gazebo topic: " << topic << std::endl;
        return false;
    }
    
    std::cout << "✓ Gazebo camera subscribed: " << topic << std::endl;
    
    // Wait for first frame
    std::cout << "Waiting for first frame..." << std::endl;
    int timeout = 50; // 5 seconds
    while (!newFrameAvailable && timeout-- > 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    
    if (!newFrameAvailable) {
        std::cerr << "Error: No frames received from Gazebo" << std::endl;
        return false;
    }
    
    std::cout << "✓ First frame received!" << std::endl;
    return true;
}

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
    sendto(mavlink_socket, buf, len, 0, 
           (struct sockaddr*)&mavlink_addr, sizeof(mavlink_addr));
}

void sendTrackingMAVLink(bool tracking, cv::Rect roi, int frameWidth, int frameHeight, uint64_t timestamp_us)
{
    mavlink_message_t msg;
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    
    if (tracking)
    {
        float center_x = roi.x + roi.width / 2.0f;
        float center_y = roi.y + roi.height / 2.0f;
        
        float angle_x = (center_x - frameWidth / 2.0f) / (frameWidth / 2.0f);
        float angle_y = (center_y - frameHeight / 2.0f) / (frameHeight / 2.0f);
        
        float size_x = (float)roi.width / frameWidth;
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
            timestamp_us, 0, MAV_FRAME_BODY_NED,
            0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
            0.0f, 0.0f, 0.0f, NULL,
            LANDING_TARGET_TYPE_VISION_OTHER, 0
        );
    }
    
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
    
    int eventCount = 0;
    while (eventCount < 10 && read(joy_fd, &js, sizeof(struct js_event)) > 0)
    {
        eventCount++;
        
        if (js.type == JS_EVENT_AXIS)
        {
            if (js.number == 4 && js.value > 1000 && last_axis4 <= 1000) {
                button1 = true;
            }
            last_axis4 = js.value;
            
            if (js.number == 6 && js.value > 1000 && last_axis6 <= 1000) {
                button0 = true;
            }
            last_axis6 = js.value;
            
            if (js.number == 5 && js.value > 1000 && last_axis5 <= 1000) {
                button2 = true;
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
    std::string gazeboTopic = "/world/iris_runway/model/iris_with_gimbal/model/gimbal/link/pitch_link/sensor/camera/image";
    bool useWebcam = false;
    int camNum = 0;
    cv::VideoCapture cap;
    
    // Argüman kontrolü
    if (argc > 1 && argv[1][0] != '/') {
        // Webcam/video mode
        useWebcam = true;
        camNum = atoi(argv[1]);
        std::cout << "\n=== WEBCAM KCF TRACKER ===" << std::endl;
        std::cout << "Camera device: " << camNum << std::endl;
        
        cap.open(camNum);
        if (!cap.isOpened()) {
            std::cerr << "Failed to open camera " << camNum << std::endl;
            return -1;
        }
        cap.set(cv::CAP_PROP_FRAME_WIDTH, 640);
        cap.set(cv::CAP_PROP_FRAME_HEIGHT, 480);
        std::cout << "✓ Camera opened successfully" << std::endl;
    } else {
        // Gazebo mode
        if (argc > 1) {
            gazeboTopic = argv[1];
        }
    
    	std::cout << "\n=== GAZEBO KCF TRACKER ===" << std::endl;
    	std::cout << "Gazebo topic: " << gazeboTopic << std::endl;
    
    	// Initialize Gazebo camera
    	if (!initGazeboCamera(gazeboTopic)) {
            std::cerr << "Failed to initialize Gazebo camera" << std::endl;
            return -1;
        }
    }
    
    // Initialize joystick
    if (!initJoystick()) {
        std::cerr << "Warning: Continuing without joystick" << std::endl;
    }
    
    // Initialize MAVLink
    if (!initMAVLink("127.0.0.1", 14550)) {
        std::cerr << "Warning: Continuing without MAVLink" << std::endl;
    }
    
    // KCF Tracker setup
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
    
    std::cout << "\n=== JOYSTICK CONTROLS ===" << std::endl;
    std::cout << "Axis 6: Show/Hide ROI (center)" << std::endl;
    std::cout << "Axis 4: Increase ROI size (+10 pixels)" << std::endl;
    std::cout << "Axis 5: Start/Stop tracking" << std::endl;
    std::cout << "Press 'R' to reset | 'Q' to quit\n" << std::endl;
    
    cv::namedWindow("Gazebo KCF Tracker", cv::WINDOW_AUTOSIZE);
    
    const double targetFPS = 30.0;
    const auto targetFrameTime = std::chrono::milliseconds(static_cast<int>(1000.0 / targetFPS));
    auto frameStartTime = std::chrono::steady_clock::now();
    auto lastHeartbeat = std::chrono::steady_clock::now();
    
    while (true)
    {
        frameStartTime = std::chrono::steady_clock::now();
        
        // Send heartbeat
        auto now = std::chrono::steady_clock::now();
        if (std::chrono::duration_cast<std::chrono::seconds>(now - lastHeartbeat).count() >= 1) {
            sendHeartbeat();
            lastHeartbeat = now;
        }
        
        // Get frame from Gazebo
       cv::Mat image;
        if (useWebcam) {
            // Webcam'den oku
            if (!cap.read(image) || image.empty()) {
                std::cerr << "Failed to read from camera" << std::endl;
                break;
            }
        } else {
            // Gazebo'dan oku
            std::lock_guard<std::mutex> lock(frameMutex);
            if (!newFrameAvailable) {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                continue;
            }
            image = currentFrame.clone();
            newFrameAvailable = false;
        }
        
        if (image.empty()) {
            continue;
        }
        
        int frameWidth = image.cols;
        int frameHeight = image.rows;
        
        // Read joystick
        bool btn0, btn1, btn2;
        readJoystick(btn0, btn1, btn2);
        
        // Button 0: Show/Hide ROI
        if (btn0 && !trackingActive) {
            auto now = std::chrono::steady_clock::now();
            auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - lastBtn0Time).count();
            
            if (elapsed > debounceMs) {
                if (!roiVisible) {
                    roiSize = 20;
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
        if (btn1 && roiVisible && !trackingActive) {
            auto now = std::chrono::steady_clock::now();
            auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - lastBtn1Time).count();
            
            if (elapsed > debounceMs) {
                roiSize += 10;
                if (roiSize > 200) roiSize = 200;
                updateCenterRoi(frameWidth, frameHeight);
                std::cout << "ROI size: " << roiSize << "x" << roiSize << std::endl;
                lastBtn1Time = now;
            }
        }
        
        // Button 2: Toggle tracking
        if (btn2) {
            auto now = std::chrono::steady_clock::now();
            auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - lastBtn2Time).count();
            
            if (elapsed > debounceMs) {
                if (trackingActive) {
                    trackingActive = false;
                    roiVisible = true;
                    std::cout << "\n✗ TRACKING STOPPED\n" << std::endl;
                } else if (roiVisible) {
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
        if (trackingActive) {
            auto start = std::chrono::system_clock::now();
            result = tracker.update(image, result);
            auto end = std::chrono::system_clock::now();
            
            std::chrono::duration<double> elapsed_seconds = end - start;
            double elap = elapsed_seconds.count() * 1000;
            totalElap += elap;
            cc++;
            
            uint64_t timestamp_us = std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::system_clock::now().time_since_epoch()
            ).count();
            sendTrackingMAVLink(true, result, frameWidth, frameHeight, timestamp_us);
        } else {
            static int no_track_counter = 0;
            if (no_track_counter++ % 30 == 0) {
                uint64_t timestamp_us = std::chrono::duration_cast<std::chrono::microseconds>(
                    std::chrono::system_clock::now().time_since_epoch()
                ).count();
                sendTrackingMAVLink(false, cv::Rect(), frameWidth, frameHeight, timestamp_us);
            }
        }
        
        // Visualization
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
                           cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 0), 2);
            }
            
            if (trackingActive) {
                cv::rectangle(display, 
                            cv::Point(result.x, result.y),
                            cv::Point(result.x + result.width, result.y + result.height),
                            cv::Scalar(255, 0, 0), 2);
                
                cv::putText(display, "TRACKING", 
                           cv::Point(result.x, result.y - 10),
                           cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 0, 0), 2);
            }
            
            std::string status = trackingActive ? "TRACKING" : 
                                (roiVisible ? "ADJUSTING ROI" : "PRESS AXIS6");
            cv::Scalar statusColor = trackingActive ? cv::Scalar(255, 0, 0) : 
                                    (roiVisible ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255));
            cv::putText(display, status, cv::Point(10, 30),
                       cv::FONT_HERSHEY_SIMPLEX, 0.7, statusColor, 2);
            
            cv::imshow("Gazebo KCF Tracker", display);
            
            char key = cv::waitKey(1);
            
            if (key == 'r' || key == 'R') {
                trackingActive = false;
                roiVisible = false;
                roiSize = 20;
                std::cout << "\n=== RESET ===" << std::endl;
            }
            
            if (key == 27 || key == 'q' || key == 'Q')
                break;
        }
        
        // Frame rate limiting
        auto frameEndTime = std::chrono::steady_clock::now();
        auto frameElapsed = std::chrono::duration_cast<std::chrono::milliseconds>(frameEndTime - frameStartTime);
        auto sleepTime = targetFrameTime - frameElapsed;
        
        if (sleepTime.count() > 0) {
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
