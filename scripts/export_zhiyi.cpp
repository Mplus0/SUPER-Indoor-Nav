#include "CampusWorld.h"
#include <algorithm>
#include <bitset>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <set>
#include <iostream>
#include <unordered_map>

namespace fs = std::filesystem;
using namespace std;
using Tri = array<Vertex,3>;
using Poly = vector<Vertex>;
const vec3 origin(22.f, .99f+.06f+.22f/2, 16.1f);
vec3 up(vec3 p) { return {p.x,-p.z,p.y}; }
float area(const Tri& t) {
    return .5f*glm::length(glm::cross(t[1].p-t[0].p,t[2].p-t[0].p));
}

#include "zhiyi_cloud.hpp"
zhiyi::Cloud cloud;

struct Obj {
    fs::path textures,dest;
    string prefix;
    ofstream obj,mtl;
    map<tuple<string,int,int,int,int>,int> materials;
    map<array<float,3>,int> positions,normals;
    map<array<float,2>,int> uvs;
    int nv=0,nn=0,nt=0;
    void open(fs::path src,fs::path dir,string name,string tag) {
        textures=src;
        dest=dir/"textures";
        prefix=tag;
        obj.exceptions(ios::badbit|ios::failbit);
        mtl.exceptions(ios::badbit|ios::failbit);
        obj.open(dir/(name+".obj"));
        mtl.open(dir/(name+".mtl"));
        obj<<setprecision(9)<<"mtllib "<<name<<".mtl\n";
    }
    int material(const string& tex,const Tri& t) {
        vec3 rgb=(t[0].color+t[1].color+t[2].color)/3.f;
        int kind=int(t[0].surface.x);
        // Limit palette growth from procedural gradients on rock and turf.
        int scale=(tex=="grass" || tex=="rock" || kind==3)?64:255;
        auto channel=[&](float v){return int(lround(v*scale));};
        auto key=make_tuple(tex,channel(rgb.x),channel(rgb.y),channel(rgb.z),kind);
        auto [it,fresh]=materials.emplace(key,int(materials.size()+1));
        if(fresh) {
            mtl<<"newmtl "<<prefix<<it->second<<"\nKd";
            for(float v:{rgb.x,rgb.y,rgb.z}) mtl<<" "<<float(channel(v))/scale;
            mtl<<"\n";
            if(kind==5 || tex=="glass" || tex=="clear") mtl<<"d 0.42\n";
            if(!tex.empty()) {
                auto file=tex+".png";
                static set<string> copied;
                if(copied.insert(file).second)
                    fs::copy_file(textures/file,dest/file,fs::copy_options::overwrite_existing);
                mtl<<"map_Kd textures/"<<file<<"\n";
            }
            mtl<<"\n";
        }
        return it->second;
    }
    template<size_t N>
    int index(map<array<float,N>,int>& table,int& total,const char* type,array<float,N> key) {
        auto [it,fresh]=table.emplace(key,total+1);
        if(fresh) {
            total++;
            obj<<type;
            for(float v:key) obj<<" "<<v;
            obj<<"\n";
        }
        return it->second;
    }
    // Batch by object and material. Position indices are shared within an
    // object, while corner normals and UVs remain independent at hard edges.
    map<string,map<int,vector<Tri>>> batches;
    void put(string name,const string& tex,const Tri& t) {
        if(area(t)<1e-10f) return;
        for(auto& v:t)
            if(!isfinite(glm::dot(v.p,v.p)+glm::dot(v.n,v.n)+glm::dot(v.uv,v.uv)))
                throw runtime_error("nonfinite "+name+" "+tex);
        batches[name][material(tex,t)].push_back(t);
    }
    void finish() {
        for(auto& [name,groups]:batches) {
            obj<<"o "<<name<<"\ng "<<name<<"\n";
            positions.clear();
            size_t count=0;
            for(auto& [id,tris]:groups) {
                obj<<"usemtl "<<prefix<<id<<"\n";
                for(auto& t:tris) {
                    if(prefix=="zy_" && name!="zhiyi_foliage") cloud.sample(t[0].p,t[1].p,t[2].p);
                    int vi[3],ti[3],ni[3];
                    for(int i=0;i<3;i++) {
                        auto& v=t[i];
                        vi[i]=index<3>(positions,nv,"v",{v.p.x,v.p.y,v.p.z});
                        ti[i]=index<2>(uvs,nt,"vt",{v.uv.x,v.uv.y});
                        ni[i]=index<3>(normals,nn,"vn",{v.n.x,v.n.y,v.n.z});
                    }
                    obj<<"f";
                    for(int i=0;i<3;i++) obj<<" "<<vi[i]<<"/"<<ti[i]<<"/"<<ni[i];
                    obj<<"\n";
                    count++;
                }
            }
            cout<<name<<" "<<count<<endl;
        }
        obj.close();
        mtl.close();
        batches.clear();
    }
} mainObj,bg;

// Split successively against the four vertical planes. Each discarded
// outside strip goes to the background exactly once, including cut edges.
void split(const Tri& t,const string& tex,string name,bool ground) {
    Poly poly(t.begin(),t.end());
    auto emit=[&](const Poly& p,bool inside) {
        for(size_t i=2;i<p.size();i++) {
            Tri tri{p[0],p[i-1],p[i]};
            if(!inside) bg.put(name,tex,tri);
            else if(ground) mainObj.put("zhiyi_ground",tex,tri);
        }
    };
    for(auto [axis,limit,sign]:array<tuple<int,float,int>,4>{{
        {0,-12.1f*Campus::S,1},{0,17*Campus::S,-1},
        {1,(origin.z-32)*Campus::S,1},{1,(origin.z-7)*Campus::S,-1}}}) {
        if(poly.empty()) return;
        Poly in,out;
        Vertex a=poly.back();
        for(auto b:poly) {
            float da=(a.p[axis]-limit)*sign,db=(b.p[axis]-limit)*sign;
            if((da<0)!=(db<0)) {
                float f=da/(da-db);
                Vertex v=a;
                v.p=glm::mix(a.p,b.p,f);
                v.p[axis]=limit;
                v.n=glm::normalize(glm::mix(a.n,b.n,f));
                v.uv=glm::mix(a.uv,b.uv,f);
                v.color=glm::mix(a.color,b.color,f);
                in.push_back(v);
                out.push_back(v);
            }
            (db<0?out:in).push_back(b);
            a=b;
        }
        emit(out,false);
        poly.swap(in);
    }
    emit(poly,true);
}

enum Layer {Arts,Terrain,Buildings,Path,Bridge};
void collect(Campus& c,int island,Layer layer,string name) {
    vec3 shift=xz((layer==Path || layer==Bridge?vec2(0):Campus::offset(island))-Campus::offset(3),0);
    for(auto& [tex,vs]:c.scene.groups) {
        if(layer==Terrain && tex!="grass" && tex!="rock") continue;
        for(size_t i=0;i<vs.size();i+=3) {
            Tri t{vs[i],vs[i+1],vs[i+2]};
            int kind=int(t[0].surface.x);
            if(layer!=Arts && (kind==3 || kind==14 || kind==19)) continue;
            for(auto& v:t) {
                v.p=up((v.p+shift-origin)*Campus::S);
                if(abs(v.p.z)<1e-5f) v.p.z=0;
                v.n=up(v.n);
            }
            if(layer==Arts) {
                string group=kind==3?"foliage":kind==5 || tex=="glass" || tex=="clear"?"glass":"structure";
                mainObj.put("zhiyi_"+group,tex,t);
                continue;
            }
            // Never punch holes in continuous terrain, lake water or roads.
            if((layer==Buildings || layer==Bridge) && tex!="water" && area(t)<.25f) continue;
            if((island==3 || layer==Bridge) && !(layer==Terrain && tex=="rock"))
                split(t,tex,name,layer==Terrain || layer==Path);
            else bg.put(name,tex,t);
        }
    }
    c.scene.groups.clear();
}
string islandName(int i) {
    static const string names[]={"archives","library","lake","zhiyi_rim","hall","technology","sports"};
    return "island_"+to_string(i)+"_"+names[i];
}
void route(Campus& c,int i,int next) {
    if(next<0) collect(c,i,Path,islandName(i));
    else collect(c,i,Bridge,"bridge_"+to_string(i)+"_"+to_string(next));
}
int main(int argc,char** argv) try {
    if(argc!=3) return 2;
    mainObj.open(argv[1],argv[2],"zhiyi_building","zy_");
    bg.open(argv[1],argv[2],"campus_bg_lowpoly","bg_");
    for(int i=0;i<Campus::islandCount;i++) {
        Campus c;
        c.terrain(i);
        collect(c,i,Terrain,islandName(i));
        switch(i) {
            case 0:c.archives();break;
            case 1:c.library();break;
            case 2:c.lakeIsland();break;
            case 3:c.arts();collect(c,i,Arts,"");break;
            case 4:c.hall();c.plaza();break;
            case 5:c.technology();break;
            case 6:c.sports();break;
        }
        if(i!=3) c.districts(i);
        collect(c,i,Buildings,islandName(i));
    }
    Campus routes;
    routes.build();
    mainObj.finish();
    cloud.write(fs::path(argv[2])/"zhiyi_building.pcd");
    bg.finish();
} catch(const exception& e) {
    cerr<<e.what()<<endl;
    return 1;
}
