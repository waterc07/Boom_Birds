// 圆柱图按方位循环平移。每个位置只投影一次，连续累加 40 个候选航向。
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

extern "C" void searchField(int count, const int32_t* offset, const float* data,
                        float height, const float* table, float* scores, int threads) {
    constexpr int rows=400, bins=6, steps=40;
    #pragma omp parallel for num_threads(threads) schedule(static)
    for (int k=0;k<count;k++) {
        alignas(64) float sum[160]{},weight[160]{},color[160]{};
        for (int i=offset[k];i<offset[k+1];i++) {
            const float* p=data+7*i;
            float slope=(p[2]-height)*p[1];
            int row=int(slope*144+200.5f);
            if (row<0 || row>=rows) continue;
            float a=p[3],b=p[5]-p[4]*slope;
            // 最近 30° 方向。无向直线不区分梯度正负。
            if (a<0) {a=-a;b=-b;}
            float u=std::abs(b);
            int dir=u<.2679492f*a ? 0 : u<a ? 1 : u<3.732051f*a ? 2 : 3;
            if (b<0 && dir!=0) dir=6-dir;
            int az=int(p[0]), phase=az%bins, start=az/bins;
            auto values=[&](int ch) {return table+((ch*rows+row)*bins+phase)*steps;};
            const float *obs=values(dir), *present=values(6), *paint=values(int(p[6])+7);
            const float w=std::min(1.f,(a*a+b*b)*2.0f);
            #pragma omp simd
            for (int j=0;j<steps;j++) {
                sum[start+j]+=w*obs[j];
                weight[start+j]+=w*present[j];
                color[start+j]+=w*paint[j];
            }
        }
        for(int j=0;j<120;j++) {
            if(j<40) {weight[j]+=weight[j+120]; sum[j]+=sum[j+120]; color[j]+=color[j+120];}
            int idx=(k*120+j)*2;
            float den=std::sqrt(85.f+weight[j]);
            scores[idx]=sum[j]/den;
            scores[idx+1]=color[j]/den;
        }
    }
}

// 局部候选沿一小段视角做多尺度搜索，特征表每行是世界点相对光心坐标及通道。
extern "C" void alignField(int count, const float* features, int samples, const float* maps,
                          const float* batch, float* scores) {
    for(int i=0;i<count;i++){
        const float *m=batch+i*12;
        float score=0, pigment=0;
        for(int j=0;j<samples;j++) {
            const float* p=features+5*j;
            float x=p[0]-m[9],y=p[1]-m[10],z=p[2]-m[11];
            float f=x*m[0]+y*m[1]+z*m[2];
            if(f<.28f)continue;
            float s=365.323744f/f;
            int u=int(325.498234f-(x*m[3]+y*m[4]+z*m[5])*s);
            int v=int(243.068563f-(x*m[6]+y*m[7]+z*m[8])*s);
            if(unsigned(u)>=640 || unsigned(v)>=480)continue;
            int pixel=v*640+u;
            score+=maps[int(p[3])+pixel];
            if(p[4]>0) pigment+=maps[int(p[4])+pixel];
        }
        scores[2*i]=score/samples;
        scores[2*i+1]=pigment/samples;
    }
}
