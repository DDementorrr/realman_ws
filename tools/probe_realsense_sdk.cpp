// Independent SDK streaming check: camera only, no ROS or robot connections.
#include <librealsense2/rs.hpp>
#include <chrono>
#include <iostream>
#include <set>
#include <thread>
int main(int argc,char**argv){
    if(argc!=2){std::cerr<<"usage: probe_realsense_sdk SERIAL\n";return 2;}
    try{
        rs2::pipeline pipe;rs2::config c;c.enable_device(argv[1]);
        c.enable_stream(RS2_STREAM_COLOR,1280,800,RS2_FORMAT_RGB8,15);
        c.enable_stream(RS2_STREAM_DEPTH,640,480,RS2_FORMAT_Z16,15);
        auto profile=pipe.start(c);rs2::align align(RS2_STREAM_COLOR);
        auto start=std::chrono::steady_clock::now();
        unsigned sets=0,color=0,depth=0,aligned=0;
        std::set<unsigned long long> colors,depths;
        while(std::chrono::steady_clock::now()-start<std::chrono::seconds(15)){
            rs2::frameset f;
            if(pipe.poll_for_frames(&f)){
                ++sets;auto cf=f.get_color_frame();auto df=f.get_depth_frame();
                if(cf){++color;colors.insert(cf.get_frame_number());}
                if(df){++depth;depths.insert(df.get_frame_number());}
                if(cf&&df){auto af=align.process(f).as<rs2::frameset>();if(af.get_depth_frame())++aligned;}
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        auto sec=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
        pipe.stop();
        std::cout<<"{\"window_s\":"<<sec<<",\"framesets\":"<<sets<<",\"color_count\":"<<color
                 <<",\"depth_count\":"<<depth<<",\"unique_color_frames\":"<<colors.size()
                 <<",\"unique_depth_frames\":"<<depths.size()<<",\"aligned_count\":"<<aligned<<"}\n";
        return sets?0:1;
    }catch(const rs2::error&e){std::cerr<<e.get_failed_function()<<": "<<e.what()<<"\n";return 3;}
}
