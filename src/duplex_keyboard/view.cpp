// A private offscreen GL context. The ROS control process never loads this library.
#define GL_GLEXT_PROTOTYPES
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GL/gl.h>
#include <algorithm>
#include <cmath>
#include <string>
#include <stdexcept>

namespace {
const char* vertex = R"(
#version 330 core
layout(location=0) in vec3 position;
layout(location=1) in vec3 normal;
layout(location=2) in vec3 color;
layout(location=3) in float kind;
uniform vec3 eye;
uniform mat3 view;
uniform vec3 drone;
uniform vec2 heading;
uniform float lens;
uniform float clockTime;
uniform float aspect;
out vec3 xyz;
flat out vec3 N, base;
flat out float mat;
out float dist;
void main() {
    mat=kind;
    N=normal;
    xyz=position;
    if (mat>=10.) {
        if (mat==12.) {
            vec2 corner=sign(xyz.xy);
            vec2 center=corner*vec2(.136,.145);
            float a=clockTime*26.*corner.x*corner.y;
            mat2 spin=mat2(cos(a),sin(a),-sin(a),cos(a));
            xyz.xy=center+spin*(xyz.xy-center);
            N.xy=spin*N.xy;
        }
        mat2 rot=mat2(heading.x,heading.y,-heading.y,heading.x);
        xyz.xy=rot*xyz.xy;
        xyz+=drone;
        N.xy=rot*N.xy;
    }
    base=color;
    vec3 q=view*(xyz-eye);
    dist=q.z;
    gl_Position=vec4(q.x*lens,q.y*lens*aspect,q.z*1.001-.068,q.z);
}
)";
const char* fragment = R"(
#version 330 core
in vec3 xyz;
flat in vec3 N,base;
flat in float mat;
in float dist;
uniform vec3 eye,drone;
uniform sampler3D density;
out vec4 pixel;
float line(vec2 uv) {
    vec2 d=abs(fract(uv-.5)-.5)/max(fwidth(uv),vec2(.0001));
    return 1.-smoothstep(.05,.8,min(d.x,d.y));
}
void main(){
    vec3 n=dot(eye-xyz,N)<0.?-N:N;
    vec3 light=normalize(vec3(-.38,-.62,.84));
    vec3 rgb=base;
    if (mat<10.) {
        // Occupancy around the visible side of a surface approximates contact shade.
        vec3 uv=(xyz+n*.10-vec3(-50.,-40.,-2.5))/vec3(100.,70.,10.);
        float occ=texture(density,uv).r;
        float ao=clamp(1.25-.93*occ,.63,1.);
        float factor=.96+.12*dot(n,light)+.04*n.z;
        if (abs(n.z)>.92 && mat==1.) {
            rgb*=1.-.15*line(xyz.xy/.8);
            rgb*=.96+.04*mod(floor(xyz.x/.8)+floor(xyz.y/.8),2.);
        } else if(mat==2.) {
            vec2 uv2=abs(n.z)>.7 ? xyz.xy : vec2(xyz.x+xyz.y,xyz.z);
            rgb*=.95+.045*sin(uv2.y*130.+2.*sin(uv2.x*3.));
            rgb*=1.-.10*line(uv2/vec2(1.3,.16));
        }
        float ceiling=cos(2.8*xyz.x)*cos(2.8*xyz.y);
        float height=xyz.z-(xyz.z>3.7 ? 3.744:0.);
        if (abs(n.z)<.1 && mat==0. && base.r>.85 && base.g>.80) {
            if(height<.11 && height>0.) rgb*=vec3(.31,.42,.46);
            else if(height>0. && height<.93) rgb*=vec3(.69,.83,.86);
            else if(height>=.93 && height<.96) rgb*=vec3(.75,.51,.29);
        }
        float nearLight=.07*max(0.,dot(n,normalize(eye-xyz)));
        rgb*=vec3(.99,1.,1.025)*(factor+nearLight)*ao*(1.+.046*ceiling);
        if (n.z>.82 && xyz.z<drone.z) {
            vec2 v=(xyz.xy-drone.xy)*vec2(1.,1.4);
            rgb*=1.-.33*exp(-dot(v,v)*14.);
        }
        if (mat==3.) rgb=vec3(1.,.996,.90);
    } else {
        rgb*=.72+.36*max(dot(n,light),0.)+.12*n.z;
        if(mat==11.) rgb=base*1.25;
    }
    pixel=vec4(mix(rgb,vec3(.65,.80,.88),smoothstep(5.,48.,dist)),1.);
}
)";

struct Renderer {
    EGLDisplay display=EGL_NO_DISPLAY;
    EGLSurface surface=EGL_NO_SURFACE;
    EGLContext context=EGL_NO_CONTEXT;
    GLuint program=0, vao=0, vbo=0, tex=0;
    GLint count=0;
    int width, height;

    void setup(int w,int h,const float* data,int vertices,const unsigned char* voxels) {
        width=w; height=h; count=vertices;
        display=eglGetPlatformDisplay(EGL_PLATFORM_SURFACELESS_MESA,EGL_DEFAULT_DISPLAY,nullptr);
        if (!eglInitialize(display,nullptr,nullptr) || !eglBindAPI(EGL_OPENGL_API))
            throw std::runtime_error("EGL initialization failed");
        const EGLint configAttrs[]={EGL_SURFACE_TYPE,EGL_PBUFFER_BIT,EGL_RENDERABLE_TYPE,EGL_OPENGL_BIT,
            EGL_RED_SIZE,8,EGL_GREEN_SIZE,8,EGL_BLUE_SIZE,8,EGL_DEPTH_SIZE,24,EGL_NONE};
        EGLint num=0;
        EGLConfig config;
        if(!eglChooseConfig(display,configAttrs,&config,1,&num) || !num)
            throw std::runtime_error("No OpenGL pbuffer config");
        const EGLint surfaceAttrs[]={EGL_WIDTH,w,EGL_HEIGHT,h,EGL_NONE};
        const EGLint ctxAttrs[]={EGL_CONTEXT_MAJOR_VERSION,3,EGL_CONTEXT_MINOR_VERSION,3,EGL_NONE};
        surface=eglCreatePbufferSurface(display,config,surfaceAttrs);
        context=eglCreateContext(display,config,EGL_NO_CONTEXT,ctxAttrs);
        if(!surface || !context || !eglMakeCurrent(display,surface,surface,context))
            throw std::runtime_error("No OpenGL 3.3 context");
        program=glCreateProgram();
        attach(GL_VERTEX_SHADER,vertex);
        attach(GL_FRAGMENT_SHADER,fragment);
        glLinkProgram(program);
        GLint ok;
        glGetProgramiv(program,GL_LINK_STATUS,&ok);
        if(!ok) throw std::runtime_error("Unable to link view shaders");
        glUseProgram(program);
        glGenVertexArrays(1,&vao);
        glBindVertexArray(vao);
        glGenBuffers(1,&vbo);
        glBindBuffer(GL_ARRAY_BUFFER,vbo);
        glBufferData(GL_ARRAY_BUFFER,count*10*sizeof(float),data,GL_STATIC_DRAW);
        for (size_t i=0;i<4;i++) {
            glVertexAttribPointer(i,i==3 ? 1:3,GL_FLOAT,GL_FALSE,10*sizeof(float),
                                  reinterpret_cast<void*>(i*3*sizeof(float)));
            glEnableVertexAttribArray(i);
        }
        glPixelStorei(GL_UNPACK_ALIGNMENT,1);
        glGenTextures(1,&tex);
        glBindTexture(GL_TEXTURE_3D,tex);
        glTexImage3D(GL_TEXTURE_3D,0,GL_R8,500,350,50,0,GL_RED,GL_UNSIGNED_BYTE,voxels);
        glTexParameteri(GL_TEXTURE_3D,GL_TEXTURE_MIN_FILTER,GL_LINEAR);
        glTexParameteri(GL_TEXTURE_3D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
        glEnable(GL_DEPTH_TEST);
        glViewport(0,0,width,height);
        glUniform1f(loc("aspect"),float(w)/h);
        if(glGetError()!=GL_NO_ERROR) throw std::runtime_error("GL buffer initialization failed");
    }
    void attach(GLenum type,const char* src) {
        GLuint shader=glCreateShader(type);
        glShaderSource(shader,1,&src,nullptr);
        glCompileShader(shader);
        GLint ok;
        glGetShaderiv(shader,GL_COMPILE_STATUS,&ok);
        if(!ok) {
            char log[1024]={};
            glGetShaderInfoLog(shader,sizeof(log),nullptr,log);
            throw std::runtime_error(log);
        }
        glAttachShader(program,shader);
        glDeleteShader(shader);
    }
    GLint loc(const char* name) const {return glGetUniformLocation(program,name);}
    ~Renderer(){
        if(display==EGL_NO_DISPLAY) return;
        eglMakeCurrent(display,EGL_NO_SURFACE,EGL_NO_SURFACE,EGL_NO_CONTEXT);
        if(context) eglDestroyContext(display,context);
        if(surface) eglDestroySurface(display,surface);
        eglTerminate(display);
        eglReleaseThread();
    }
};
thread_local std::string error;
}
extern "C" Renderer* view_open(int w,int h,const float* data,int count,const unsigned char* voxels) {
    auto r=new Renderer;
    try {r->setup(w,h,data,count,voxels); return r;}
    catch (const std::exception& e) {error=e.what(); delete r; return nullptr;}
}
extern "C" const char* view_error(){return error.c_str();}
extern "C" int view_draw(Renderer* r,const float* params,int count,unsigned char* pixels) {
    glClearColor(.70,.84,.92,1.);
    glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
    glUniform3fv(r->loc("eye"),1,params);
    glUniformMatrix3fv(r->loc("view"),1,GL_TRUE,params+3);
    glUniform3fv(r->loc("drone"),1,params+12);
    glUniform2f(r->loc("heading"),std::cos(params[15]),std::sin(params[15]));
    glUniform1f(r->loc("lens"),params[16]);
    glUniform1f(r->loc("clockTime"),params[17]);
    glDrawArrays(GL_TRIANGLES,0,std::min(r->count,count));
    glReadPixels(0,0,r->width,r->height,GL_RGBA,GL_UNSIGNED_BYTE,pixels);
    return glGetError();
}
extern "C" void view_close(Renderer* r) {delete r;}
