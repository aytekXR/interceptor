#include <iostream>
#include <fstream>
#include <sstream>
#include <algorithm>
#include <vector>
#include <string>
#include <numeric>
#include <chrono>
#include <opencv2/core/core.hpp>
#include <opencv2/opencv.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <inttypes.h>
#include <unistd.h>
#include <stdio.h>
#include <sys/types.h>
#include <dirent.h>
#include "kcftracker.hpp"

cv::Rect box;
bool startSelection = false;
bool selectObject = false;
cv::Mat imageRgb;
const std::string windowTitle = "Select roi";

void onMouse(int event, int x, int y, int, void*)
{
    if (!selectObject)
    {
        switch (event)
        {
        case cv::EVENT_LBUTTONDOWN:
            //set origin of the bounding box
            startSelection = true;
            box.x = x;
            box.y = y;
            break;
        case cv::EVENT_LBUTTONUP:
            //set width and height of the bounding box
            box.width = abs(x - box.x);
            box.height = abs(y - box.y);
            startSelection = false;
            break;
        case cv::EVENT_MOUSEMOVE:
            if (startSelection && !selectObject)
            {
                //draw the bounding box
                cv::Mat currentFrame;
                imageRgb.copyTo(currentFrame);
                cv::rectangle(currentFrame, cv::Point((int)box.x, (int)box.y),
                              cv::Point(x, y), cv::Scalar(0, 0, 255), 2, 1);
                cv::imshow(windowTitle.c_str(), currentFrame);
                cv::moveWindow(windowTitle.c_str(), 200, 100);
            }
            break;
        }
    }
}

int selectBox(cv::Mat &frameRgb, cv::Rect &box)
{
    int size = -1;

    frameRgb.copyTo(imageRgb);
    startSelection = false;
    selectObject = false;

//    cv::putText(imageRgb, "Select ROI and press 's'", cv::Point(20, 30),
//                cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 0, 255), 2);

    cv::imshow(windowTitle.c_str(), imageRgb);
    cv::moveWindow(windowTitle.c_str(), 200, 100);
    cv::setMouseCallback(windowTitle.c_str(), onMouse, 0);

    while (selectObject == false)
    {
        char c = (char)cv::waitKey(10);

        if (c == 27 || c == 'q' || c == 'Q')
            return false;

        if (c == 's' && (box.width > 0 && box.height > 0))
        {
            if(box.height > box.width)
                size = box.height;
            else
                size = box.width;

            selectObject = true;
        }

        if (cv::getWindowProperty(windowTitle.c_str(), cv::WND_PROP_AUTOSIZE) == -1)
            break;
    }

    cv::setMouseCallback(windowTitle.c_str(), 0, 0);
    cv::destroyWindow(windowTitle.c_str());

    return size;
}

int main(int argc, char* argv[])
{
    std::string path;
    int camNum = -1;
    int numTracker = 1;
    int rectTh = 100;
    float changePadding = 2.5f;

//    path = "../data/track4.avi";
    path = "../data/track9.avi";
//    path = "0";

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
        numTracker = std::stoi(argv[2]);

    if(argc>3)
        rectTh = std::stoi(argv[3]);

    if(argc>4)
        changePadding = std::stof(argv[4]);

    std::cout<<"path: "<<path<<std::endl;
    std::cout<<"numTracker: "<<numTracker<<std::endl;
    std::cout<<"rectTh: "<<rectTh<<std::endl;
    std::cout<<"padding: "<<changePadding<<std::endl;

    bool hog = true;
    bool fw = false;  // fixedwindow
    bool ms = true;   // multiscale
    bool lab = false;
    bool cn = false;
    bool gray = false;

    // Tracker results
    cv::Rect result;
    cv::Rect result2;
    cv::Rect result3;

    KCFTracker tracker(hog, fw, ms, lab, cn, gray, rectTh, changePadding);

    KCFTracker tracker2(hog, fw, ms, lab, cn, gray, rectTh, changePadding);

    KCFTracker tracker3(hog, fw, ms, lab, cn, gray, rectTh, changePadding);

    cv::Mat image;

    bool show_visualization = true;

    bool isFirst = true;

    cv::VideoCapture cap;

    if(camNum == -1)
    {
        cap.open(path);
    }
    else
    {
        cap.open(camNum);
        cap.set(cv::CAP_PROP_FRAME_WIDTH, 640);
        cap.set(cv::CAP_PROP_FRAME_HEIGHT, 480);
    }

    int cc = 0;
    double totalElap = 0.0;

    while(true)
    {
        cap.read(image);

        if(image.empty())
            break;

        if (isFirst)
        {
            if(!selectBox(image, box))
                break;
            result = box;
            tracker.init(result, image);

            if(numTracker>1)
            {
                if(!selectBox(image, box))
                    break;
                result2 = box;
                tracker2.init(result2, image);
            }

            if(numTracker>2)
            {
                if(!selectBox(image, box))
                    break;
                result3 = box;
                tracker3.init(result3, image);
            }

            isFirst = false;
        }
//        if (isFirst)
//        {
////            result.x = 324; result.y = 338; result.width = 46; result.height = 36;
//            result.x = 764; result.y = 413; result.width = 111; result.height = 101;
//            tracker.init(result, image);
//            isFirst = false;
//        }
        else
        {
            auto start = std::chrono::system_clock::now();

            result = tracker.update(image, result);

            if(numTracker>1)
                result2 = tracker2.update(image, result2);

            if(numTracker>2)
                result3 = tracker3.update(image, result3);

            auto end = std::chrono::system_clock::now();
            std::chrono::duration<double> elapsed_seconds = end - start;

            double elap = (double)elapsed_seconds.count()*1000;
            totalElap += elap;
            cc++;
//            std::cout << "time: " << elap << " ms" << std::endl;
        }

        if (show_visualization)
        {
            cv::rectangle(image, cv::Point(result.x, result.y),
                          cv::Point(result.x+result.width, result.y+result.height),
                          cv::Scalar(0, 128, 255), 2);

            if(numTracker>1)
                cv::rectangle(image, cv::Point(result2.x, result2.y),
                              cv::Point(result2.x+result2.width, result2.y+result2.height),
                              cv::Scalar(255, 128, 0), 2);

            if(numTracker>2)
                cv::rectangle(image, cv::Point(result3.x, result3.y),
                              cv::Point(result3.x+result3.width, result3.y+result3.height),
                              cv::Scalar(255, 0, 128), 2);

//            cv::resize(image, image, cv::Size(), 0.5, 0.5);
            cv::imshow("track", image);

            char key = cv::waitKey(10);

            if (key == 'r')
                isFirst = true;

            if (key == 27 || key == 'q' || key == 'Q')
                break;
        }
    }

    std::cout << "time: " << (double)totalElap/cc << " ms" << std::endl;

    cv::destroyAllWindows();

    return 0;
}
