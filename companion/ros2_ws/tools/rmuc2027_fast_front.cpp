// 27UC 前视仿真。分块独立写深度与亮度，保持各像素原有三角面遍历顺序。
// 投影、边界取整和超采样与 rmuc2027_front_render.cpp 的 select.so 一致。
#include <atomic>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

// 面积阈值以超采样像素面积的两倍表示。2x 模式下 2.f 约等于原图 0.25 px²。
#ifndef RMUC_MIN_AREA
#define RMUC_MIN_AREA 2.f
#endif

#ifndef RMUC_FAST_THREADS
#define RMUC_FAST_THREADS 4
#endif

namespace {
struct Vec {
    float x,y,z;
    Vec operator+(Vec b) const { return {x+b.x,y+b.y,z+b.z}; }
    Vec operator-(Vec b) const { return {x-b.x,y-b.y,z-b.z}; }
    Vec operator*(float k) const { return {x*k,y*k,z*k}; }
    float get(int axis) const { return axis==0 ? x : axis==1 ? y : z; }
};
float dot(Vec a, Vec b){ return a.x*b.x+a.y*b.y+a.z*b.z; }
Vec cross(Vec a, Vec b){ return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x}; }
Vec minimum(Vec a, Vec b){return {std::min(a.x,b.x),std::min(a.y,b.y),std::min(a.z,b.z)};}
Vec maximum(Vec a, Vec b){return {std::max(a.x,b.x),std::max(a.y,b.y),std::max(a.z,b.z)};}
template<class Pixel> struct Triangle {
    Vec a,b,c;
    float area;
    Pixel intensity;
    float centroid(int k) const {return a.get(k)+b.get(k)+c.get(k);}
};
struct Box {
    Vec lo, hi;
    int begin, end, right;
    float maxArea;
};
struct Plane {
    Vec n;
    float d;
    bool outside(const Box& box) const {
        Vec p{n.x>0?box.hi.x:box.lo.x, n.y>0?box.hi.y:box.lo.y, n.z>0?box.hi.z:box.lo.z};
        return dot(n,p) < d;
    }
};

template<class Pixel> class Renderer {
    static constexpr int CHANNELS = sizeof(Pixel);
    using Face = Triangle<Pixel>;
    std::vector<Face> faces;
    std::vector<Box> boxes;
    int fixedFaces=0, fixedNodes=0;
    std::vector<float> buffer;
    std::vector<Pixel> pixels;
    struct Tile {
        int x0,x1,y0,y1;
        std::array<Plane,6> planes;
    };
    static constexpr int COLUMNS=3, ROWS=4;
    std::vector<std::thread> workers;
    std::mutex mutex;
    std::condition_variable start, done;
    std::atomic<int> next{0};
    unsigned serial=0;
    size_t pending=0;
    bool quit=false;
    Vec eye,forward,left,up;
    int w,h,scale;
    float fx,cx,cy;
    static constexpr float NEAR = .05f;
    static constexpr float FAR = 15.f;

    int build(int i,int j){
        Vec lo=faces[i].a, hi=lo;
        float maxArea=0;
        for(int k=i;k<j;k++){
            const auto& f=faces[k];
            maxArea=std::max(maxArea,f.area);
            lo=minimum(lo,minimum(f.a,minimum(f.b,f.c)));
            hi=maximum(hi,maximum(f.a,maximum(f.b,f.c)));
        }
        int idx=int(boxes.size());
        boxes.push_back({lo,hi,i,j,0,maxArea});
        if(j-i>48){
            Vec span=hi-lo;
            int axis=span.x>span.y ? 0 : 1;
            if(span.z>span.get(axis)) axis=2;
            int m=(i+j)/2;
            std::nth_element(faces.begin()+i,faces.begin()+m,faces.begin()+j,
                [axis](const Face& a, const Face& b){return a.centroid(axis)<b.centroid(axis);});
            build(i,m);
            int right=build(m,j);
            boxes[idx].right=right;
        }
        return idx;
    }
    Vec local(Vec v) const {
        v=v-eye;
        return {dot(v,left),dot(v,up),dot(v,forward)};
    }
    Vec project(Vec p) const {
        float inv=1.f/p.z;
        return {cx-fx*p.x*inv,cy-fx*p.y*inv,inv};
    }
    void draw(const Tile& tile,Vec a,Vec b,Vec c,Pixel value){
        a=project(a); b=project(b); c=project(c);
        if(std::max({a.x,b.x,c.x})<.5f || std::min({a.x,b.x,c.x})>=w-.5f) return;
        if(a.y>b.y) std::swap(a,b);
        if(b.y>c.y) std::swap(b,c);
        if(a.y>b.y) std::swap(a,b);
        int begin=std::max(tile.y0,int(std::ceil(a.y-.5f)));
        int end=std::min(tile.y1,int(std::ceil(c.y-.5f)));
        if(end<=begin) return;
        int mid=int(std::ceil(b.y-.5f));
        Vec ac=(c-a)*(1.f/(c.y-a.y));
        float dx=b.x-a.x-(b.y-a.y)*ac.x;
        if(std::abs(dx)<1e-5f) return;
        float dz=(b.z-a.z-(b.y-a.y)*ac.z)/dx;
        auto strip=[&](Vec start, Vec stop, int y0,int y1){
            if(y0>=y1) return;
            float slope=(stop.x-start.x)/(stop.y-start.y);
            for(int y=y0;y<y1;y++){
                float off=y+.5f-a.y;
                float x0=a.x+off*ac.x;
                float x1=start.x+(y+.5f-start.y)*slope;
                int first=std::max(tile.x0,int(std::ceil(std::min(x0,x1)-.5f)));
                int last=std::min(tile.x1,int(std::ceil(std::max(x0,x1)-.5f)));
                float base=a.z+off*ac.z;
                for(int x=first;x<last;x++){
                    int k=y*w+x;
                    float z=base+(x+.5f-x0)*dz;
                    if(z>buffer[k]){
                        pixels[k]=value;
                        buffer[k]=z;
                    }
                }
            }
        };
        strip(a,b,begin,std::min(mid,end));
        strip(b,c,std::max(mid,begin),end);
    }
    void renderNode(int id,const Tile& tile){
        const Box& box=boxes[id];
        Vec p{forward.x>0?box.lo.x:box.hi.x, forward.y>0?box.lo.y:box.hi.y,
              forward.z>0?box.lo.z:box.hi.z};
        float nearest=dot(forward,p-eye)-1e-4f;
        if(nearest>NEAR && box.maxArea*fx*fx < RMUC_MIN_AREA*nearest*nearest) return;
        for(const auto& plane:tile.planes) if(plane.outside(box)) return;
        if(box.right){
            renderNode(id+1,tile); renderNode(box.right,tile); return;
        }
        for(int i=box.begin;i<box.end;i++){
            const auto& f=faces[i];
            Vec a=local(f.a),b=local(f.b),c=local(f.c);
            float near=std::min({a.z,b.z,c.z});
            if(near>FAR) continue;
            if(near>=NEAR){
                if(f.area*fx*fx >= RMUC_MIN_AREA*near*near) draw(tile,a,b,c,f.intensity);
                continue;
            }
            if(std::max({a.z,b.z,c.z})<NEAR) continue;
            // 截近裁剪平面，保留跨平面的大地面片。
            Vec p=c,out[4];
            int n=0;
            for(Vec q:{a,b,c}){
                if((p.z>=NEAR)!=(q.z>=NEAR))
                    out[n++]=p+(q-p)*((NEAR-p.z)/(q.z-p.z));
                if(q.z>=NEAR) out[n++]=q;
                p=q;
            }
            for(int j=2;j<n;j++) draw(tile,out[0],out[j-1],out[j],f.intensity);
        }
    }
    void drawTiles(){
        auto plane=[&](Vec n,float d=0.f){return Plane{n,d+dot(eye,n)};};
        int id;
        while((id=next.fetch_add(1,std::memory_order_relaxed))<COLUMNS*ROWS){
            int col=id%COLUMNS, row=id/COLUMNS;
            int x0=w*col/COLUMNS, x1=w*(col+1)/COLUMNS;
            int y0=h*row/ROWS, y1=h*(row+1)/ROWS;
            Tile tile{x0,x1,y0,y1,
                {plane(forward,NEAR),plane(forward*(-1),-FAR),
                 plane(forward*(cx-x0)-left*fx),plane(forward*(x1-cx)+left*fx),
                 plane(forward*(cy-y0)-up*fx),plane(forward*(y1-cy)+up*fx)}};
            if(fixedFaces) renderNode(0,tile);
            if(int(boxes.size())>fixedNodes) renderNode(fixedNodes,tile);
        }
    }
    void worker(){
        unsigned seen=0;
        std::unique_lock<std::mutex> lock(mutex);
        for(;;){
            start.wait(lock,[&]{return quit || seen!=serial;});
            if(quit) return;
            seen=serial;
            lock.unlock();
            drawTiles();
            lock.lock();
            if(--pending==0) done.notify_one();
        }
    }
    void stop(){
        {
            std::lock_guard<std::mutex> lock(mutex);
            quit=true;
        }
        start.notify_all();
        for(auto& t:workers) t.join();
    }
public:
    ~Renderer(){stop();}
    Renderer(const float* raw,int count,int ss):w(640*ss),h(480*ss),scale(ss),
            fx(365.323744f*ss),cx(325.498234f*ss),cy(243.068563f*ss){
        faces.reserve(count+36);
        append(raw,count);
        fixedFaces=int(faces.size());
        if(fixedFaces) build(0,fixedFaces);
        fixedNodes=int(boxes.size());
        buffer.resize(w*h);pixels.resize(w*h);
        try {
            for(int i=1;i<RMUC_FAST_THREADS;i++) workers.emplace_back([this]{worker();});
        } catch(...){
            stop();
            throw;
        }
    }
    void append(const float* raw,int count){
        for(int k=0;k<count;k++,raw+=9+CHANNELS){
            Vec a{raw[0],raw[1],raw[2]},b{raw[3],raw[4],raw[5]},c{raw[6],raw[7],raw[8]};
            Vec normal=cross(b-a,c-a);
            float area=std::sqrt(dot(normal,normal));
            if(area<=1e-12f) continue;
            float lambert=std::abs(dot(normal,{-.154f,.221f,.963f}))/area;
            float light=raw[9]<0 ? 1.f : .55f+.45f*lambert;
            auto shade=[&](float v){ return uint8_t(std::min(255.f,std::abs(v)*light+.5f)); };
            Pixel value;
            if constexpr(CHANNELS==1) value=shade(raw[9]);
            else value={shade(raw[9]),shade(raw[10]),shade(raw[11])};
            faces.push_back({a,b,c,area,value});
        }
    }
    // 只重建运动物体的子树。调用者在两帧之间独占场景，所有面共用深度缓冲。
    void setMovers(const float* raw,int count){
        faces.resize(fixedFaces);
        boxes.resize(fixedNodes);
        append(raw,count);
        if(int(faces.size())>fixedFaces) build(fixedFaces,int(faces.size()));
    }
    void render(const float* pos,const float* r,uint8_t* image){
        eye={pos[0],pos[1],pos[2]};
        forward={r[0],r[3],r[6]};left={r[1],r[4],r[7]};up={r[2],r[5],r[8]};
        std::fill(buffer.begin(),buffer.end(),1.f/FAR);
        std::memset(pixels.data(),15,pixels.size()*CHANNELS);
        if(!faces.empty()){
            {
                std::lock_guard<std::mutex> lock(mutex);
                next.store(0,std::memory_order_relaxed);
                pending=workers.size();
                serial++;
            }
            start.notify_all();
            drawTiles();
            std::unique_lock<std::mutex> lock(mutex);
            done.wait(lock,[&]{return pending==0;});
        }
        const auto* src=reinterpret_cast<const uint8_t*>(pixels.data());
        if(scale==1) std::memcpy(image,src,pixels.size()*CHANNELS);
        else for(int y=0;y<h;y+=2) for(int x=0;x<w;x+=2){
            int i=(y*w+x)*CHANNELS;
            for(int c=0;c<CHANNELS;c++){
                const uint8_t* p=src+i+c;
                *image++=uint8_t((p[0]+p[CHANNELS]+p[w*CHANNELS]+p[(w+1)*CHANNELS]+2)/4);
            }
        }
    }
};
using Scene = Renderer<uint8_t>;
using RGB = std::array<uint8_t,3>;
static_assert(sizeof(RGB)==3);
using ColorScene = Renderer<RGB>;
}

extern "C" void* makeScene(const float* faces,int n,int scale){
    try { return new Scene(faces,n,scale); }
    catch (...) { return nullptr; }
}
extern "C" void freeScene(void* scene){ delete static_cast<Scene*>(scene); }
extern "C" void renderFrame(void* scene,const float* p,const float* r,uint8_t* out){
    static_cast<Scene*>(scene)->render(p,r,out);
}

// 彩色场景每面 9 个顶点分量加 3 个 RGB 分量，旧灰度接口仍按 10 个浮点数读取。
extern "C" void* makeSceneRGB(const float* faces,int n,int scale){
    try { return new ColorScene(faces,n,scale); }
    catch (...) { return nullptr; }
}
extern "C" void freeSceneRGB(void* scene){ delete static_cast<ColorScene*>(scene); }
extern "C" int setMoversRGB(void* scene,const float* faces,int n){
    if(!scene || n<0 || n>36 || (!faces && n)) return -1;
    try {static_cast<ColorScene*>(scene)->setMovers(faces,n); return 0;}
    catch (...) {return -2;}
}
extern "C" void renderFrameRGB(void* scene,const float* p,const float* r,uint8_t* out){
    static_cast<ColorScene*>(scene)->render(p,r,out);
}
