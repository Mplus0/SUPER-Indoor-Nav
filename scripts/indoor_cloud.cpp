#include "zhiyi_cloud.hpp"
int main(int argc, char** argv) {
    if (argc!=3) return 2;
    std::ifstream in(argv[1],std::ios::binary);
    zhiyi::Cloud cloud;
    glm::vec3 p[3];
    static_assert(sizeof(p)==36);
    while(in.read(reinterpret_cast<char*>(p),sizeof(p))) {
        const float area2=glm::length(glm::cross(p[1]-p[0],p[2]-p[0]));
        if(!std::isfinite(area2)) return 3;
        if(area2>1e-9f) cloud.sample(p[0],p[1],p[2]);
    }
    if(!in.eof() || in.gcount() || cloud.points.empty()) return 4;
    cloud.write(argv[2]);
}
