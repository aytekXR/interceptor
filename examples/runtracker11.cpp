int main(int argc, char* argv[])
{
    // ... (önceki kodlar aynı)
    
    bool show_visualization = true;
    bool isFirst = true;
    bool isPaused = false;  // ← YENİ: Pause durumu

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

    if(!cap.isOpened())
    {
        std::cout << "Error: Could not open video!" << std::endl;
        return -1;
    }

    int cc = 0;
    double totalElap = 0.0;

    std::cout << "\n=== CONTROLS ===" << std::endl;
    std::cout << "P: Pause/Resume" << std::endl;
    std::cout << "SPACE (when paused): Next frame" << std::endl;
    std::cout << "S (when paused): Select ROI and start tracking" << std::endl;
    std::cout << "R (when tracking): Reset ROI" << std::endl;
    std::cout << "Q/ESC: Quit\n" << std::endl;

    while(true)
    {
        if(!isPaused || isFirst) {
            cap.read(image);
        }

        if(image.empty())
            break;

        // ========== PAUSE CONTROL ==========
        if (isPaused && !isFirst)
        {
            cv::Mat displayFrame = image.clone();
            
            // Pause indicator
            cv::putText(displayFrame, "=== PAUSED ===", 
                        cv::Point(20, 30), cv::FONT_HERSHEY_SIMPLEX, 
                        1.0, cv::Scalar(0, 0, 255), 2);
            
            cv::putText(displayFrame, "SPACE: Next frame | S: Select ROI | P: Resume | Q: Quit", 
                        cv::Point(20, 70), cv::FONT_HERSHEY_SIMPLEX, 
                        0.6, cv::Scalar(0, 255, 0), 2);
            
            int frameNum = (int)cap.get(cv::CAP_PROP_POS_FRAMES);
            std::string frameInfo = "Frame: " + std::to_string(frameNum);
            cv::putText(displayFrame, frameInfo, 
                        cv::Point(20, 100), cv::FONT_HERSHEY_SIMPLEX, 
                        0.6, cv::Scalar(0, 255, 0), 2);
            
            cv::imshow("track", displayFrame);
            
            char key = cv::waitKey(0);
            
            if (key == ' ')  // Space - next frame
            {
                cap.read(image);
                if(image.empty()) {
                    std::cout << "End of video!" << std::endl;
                    break;
                }
                continue;
            }
            else if (key == 's' || key == 'S')  // Select ROI
            {
                isFirst = true;
                isPaused = false;
                continue;
            }
            else if (key == 'p' || key == 'P')  // Resume
            {
                isPaused = false;
                std::cout << "Resumed" << std::endl;
                continue;
            }
            else if (key == 27 || key == 'q' || key == 'Q')
            {
                break;
            }
        }
        // ========== END PAUSE CONTROL ==========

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
            std::cout << "\n=== TRACKING STARTED ===" << std::endl;
        }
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

            cv::imshow("track", image);

            char key = cv::waitKey(10);

            if (key == 'p' || key == 'P')  // Pause
            {
                isPaused = true;
                std::cout << "Paused - Press SPACE for next frame, S to select ROI, P to resume" << std::endl;
            }

            if (key == 'r' || key == 'R')
            {
                isFirst = true;
            }

            if (key == 27 || key == 'q' || key == 'Q')
                break;
        }
    }

    if(cc > 0)
        std::cout << "\nAverage processing time: " << (double)totalElap/cc << " ms" << std::endl;

    cv::destroyAllWindows();

    return 0;
}
