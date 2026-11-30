// Direct SDK probe to separate USB/SDK streaming failures from ROS/DDS.
#include <librealsense2/rs.hpp>
#include <chrono>
#include <iostream>
#include <string>
#include <thread>
int main(int argc, char** argv) {
    const std::string mode = argc > 1 ? argv[1] : "both";
    if (mode != "depth" && mode != "color" && mode != "both") return 2;
    try {
        rs2::pipeline pipeline;
        rs2::config config;
        config.enable_device("109622071827");
        if (mode != "color") config.enable_stream(RS2_STREAM_DEPTH,480,270,RS2_FORMAT_Z16,6);
        if (mode != "depth") config.enable_stream(RS2_STREAM_COLOR,424,240,RS2_FORMAT_RGB8,6);
        auto profile=pipeline.start(config);
        auto begin=std::chrono::steady_clock::now();
        unsigned sets=0, color=0, depth=0;
        while (std::chrono::steady_clock::now()-begin < std::chrono::seconds(12)) {
            rs2::frameset frames;
            if (pipeline.poll_for_frames(&frames)) {
                ++sets;
                if (frames.get_color_frame()) ++color;
                if (frames.get_depth_frame()) ++depth;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        pipeline.stop();
        std::cout << "mode="<<mode<<" framesets="<<sets<<" color="<<color<<" depth="<<depth<<std::endl;
        return sets ? 0 : 1;
    } catch (const rs2::error& e) {
        std::cerr << e.get_failed_function() << ": " << e.what() << std::endl;
        return 2;
    }
}
