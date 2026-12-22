// CPU 27UC 灰度渲染，FLU 前视，Z 缓冲存光轴深度倒数。单个实例按帧串行调用。
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

// 面积阈值以超采样像素面积的两倍表示。2x 模式下 2.f 约等于原图 0.25 px²。
#ifndef RMUC_MIN_AREA
#define RMUC_MIN_AREA .02f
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
struct Face {
    Vec a,b,c;
    float area;
    uint8_t intensity;
    float centroid(int k) const {return a.get(k)+b.get(k)+c.get(k);}
};
struct Box {
    Vec lo, hi;
    int begin, end, right;
};
struct Plane {
    Vec n;
    float d;
    bool outside(const Box& box) const {
        Vec p{n.x>0?box.hi.x:box.lo.x, n.y>0?box.hi.y:box.lo.y, n.z>0?box.hi.z:box.lo.z};
        return dot(n,p) < d;
    }
};

class Scene {
    std::vector<Face> faces;
    std::vector<Box> boxes;
    std::vector<float> buffer;
    std::vector<uint8_t> gray;
    std::array<Plane,6> planes;
    Vec eye,forward,left,up;
    int w,h,scale;
    float fx,cx,cy;
    static constexpr float NEAR = .05f;
    static constexpr float FAR = 15.f;

    int build(int i,int j){
        Vec lo=faces[i].a, hi=lo;
        for(int k=i;k<j;k++){
            const auto& f=faces[k];
            lo=minimum(lo,minimum(f.a,minimum(f.b,f.c)));
            hi=maximum(hi,maximum(f.a,maximum(f.b,f.c)));
        }
        int idx=int(boxes.size());
        boxes.push_back({lo,hi,i,j,0});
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
    void draw(Vec a,Vec b,Vec c,uint8_t value){
        a=project(a); b=project(b); c=project(c);
        if(std::max({a.x,b.x,c.x})<.5f || std::min({a.x,b.x,c.x})>=w-.5f) return;
        if(a.y>b.y) std::swap(a,b);
        if(b.y>c.y) std::swap(b,c);
        if(a.y>b.y) std::swap(a,b);
        int begin=std::max(0,int(std::ceil(a.y-.5f)));
        int end=std::min(h,int(std::ceil(c.y-.5f)));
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
                int first=std::max(0,int(std::ceil(std::min(x0,x1)-.5f)));
                int last=std::min(w,int(std::ceil(std::max(x0,x1)-.5f)));
                float base=a.z+off*ac.z;
                for(int x=first;x<last;x++){
                    int k=y*w+x;
                    float z=base+(x+.5f-x0)*dz;
                    if(z>buffer[k]){
                        gray[k]=value;
                        buffer[k]=z;
                    }
                }
            }
        };
        strip(a,b,begin,std::min(mid,end));
        strip(b,c,std::max(mid,begin),end);
    }
    void renderNode(int id){
        const Box& box=boxes[id];
        for(auto plane:planes) if(plane.outside(box)) return;
        if(box.right){
            renderNode(id+1); renderNode(box.right); return;
        }
        for(int i=box.begin;i<box.end;i++){
            const auto& f=faces[i];
            Vec a=local(f.a),b=local(f.b),c=local(f.c);
            float near=std::min({a.z,b.z,c.z});
            if(near>FAR) continue;
            if(near>=NEAR){
                if(f.area*fx*fx >= RMUC_MIN_AREA*near*near) draw(a,b,c,f.intensity);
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
            for(int j=2;j<n;j++) draw(out[0],out[j-1],out[j],f.intensity);
        }
    }
public:
    Scene(const float* raw,int count,int ss):w(640*ss),h(480*ss),scale(ss),
            fx(365.323744f*ss),cx(325.498234f*ss),cy(243.068563f*ss){
        faces.reserve(count);
        for(int k=0;k<count;k++,raw+=10){
            Vec a{raw[0],raw[1],raw[2]},b{raw[3],raw[4],raw[5]},c{raw[6],raw[7],raw[8]};
            Vec normal=cross(b-a,c-a);
            float area=std::sqrt(dot(normal,normal));
            if(area<=1e-12f) continue;
            float lambert=std::abs(dot(normal,{-.154f,.221f,.963f}))/area;
            float light=raw[9]<0 ? 1.f : .55f+.45f*lambert;
            uint8_t value=uint8_t(std::min(255.f,std::abs(raw[9])*light+.5f));
            faces.push_back({a,b,c,area,value});
        }
        if(!faces.empty()) build(0,int(faces.size()));
        buffer.resize(w*h);gray.resize(w*h);
    }
    void render(const float* pos,const float* r,uint8_t* image){
        eye={pos[0],pos[1],pos[2]};
        forward={r[0],r[3],r[6]};left={r[1],r[4],r[7]};up={r[2],r[5],r[8]};
        auto plane=[&](Vec n,float d=0.f){return Plane{n,d+dot(eye,n)};};
        planes={plane(forward,NEAR),plane(forward*(-1),-FAR),
                plane(forward*cx-left*fx),plane(forward*(w-cx)+left*fx),
                plane(forward*cy-up*fx),plane(forward*(h-cy)+up*fx)};
        std::fill(buffer.begin(),buffer.end(),1.f/FAR);
        std::fill(gray.begin(),gray.end(),uint8_t(15));
        if(!faces.empty()) renderNode(0);
        if(scale==1) std::copy(gray.begin(),gray.end(),image);
        else for(int y=0;y<h;y+=2) for(int x=0;x<w;x+=2){
            int i=y*w+x;
            *image++=uint8_t((gray[i]+gray[i+1]+gray[i+w]+gray[i+w+1]+2)/4);
        }
    }
};
}

extern "C" void* makeScene(const float* faces,int n,int scale){
    try { return new Scene(faces,n,scale); }
    catch (...) { return nullptr; }
}
extern "C" void freeScene(void* scene){ delete static_cast<Scene*>(scene); }
extern "C" void renderFrame(void* scene,const float* p,const float* r,uint8_t* out){
    static_cast<Scene*>(scene)->render(p,r,out);
}
