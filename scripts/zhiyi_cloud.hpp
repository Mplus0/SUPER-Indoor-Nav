#pragma once
#include <glm/glm.hpp>
#include <algorithm>
#include <array>
#include <bitset>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <unordered_map>
#include <vector>
namespace zhiyi {
using namespace std;
using glm::vec3;
namespace fs = std::filesystem;
// Use the first actual surface sample in each cell. Sparse 8^3 bit blocks
// avoid both a dense 3-D array and one hash allocation per point.
struct Cloud {
    unordered_map<uint64_t,bitset<512>> blocks;
    vector<array<float,3>> points;
    void add(vec3 p) {
        uint64_t key=0;
        unsigned bit=0;
        for(int i=0;i<3;i++) {
            int q=int(floor(double(p[i])*20))+32768;
            if(q<0 || q>=65536) throw runtime_error("point out of range");
            key=(key<<13)|(q>>3);
            bit=(bit<<3)|(q&7);
        }
        auto& block=blocks[key];
        if(!block[bit]) {
            block.set(bit);
            points.push_back({p.x,p.y,p.z});
        }
    }
    void sample(vec3 a,vec3 b,vec3 c) {
        // Parallel scan lines along the longest edge, including all boundaries.
        // Divide by perpendicular altitude so skinny frames stay inexpensive.
        if(glm::distance(a,c)>glm::distance(a,b)) swap(b,c);
        if(glm::distance(b,c)>glm::distance(a,b)) swap(a,c);
        constexpr float step=.025f;
        int rows=max(1,int(ceil(glm::length(glm::cross(b-a,c-a))/glm::distance(a,b)/step)));
        for(int j=0;j<rows;j++) {
            float f=float(j)/rows;
            vec3 l=a+(c-a)*f,r=b+(c-b)*f;
            int cols=max(1,int(ceil(glm::distance(l,r)/step)));
            for(int k=0;k<=cols;k++) add(k==cols?r:l+(r-l)*(float(k)/cols));
        }
        add(c);
    }
    void write(fs::path path) {
        static_assert(sizeof(points[0])==12);
        ofstream out(path,ios::binary);
        out.exceptions(ios::failbit|ios::badbit);
        out<<"# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z\n"
              "SIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH "<<points.size()
           <<"\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS "<<points.size()<<"\nDATA binary\n";
        out.write(reinterpret_cast<const char*>(points.data()),12*points.size());
        out.close();
        cout<<"PCD points "<<points.size()<<endl;
    }
};

}
