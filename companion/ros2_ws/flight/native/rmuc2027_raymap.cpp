// 基于 27UC landmark 的 raymap.cpp。保留双精度相交测试和地胶标记。
#include <algorithm>
#include <vector>
#include <cmath>
#include <cstdint>
#include <limits>
using namespace std;
struct V {
    double x[3];
    V operator-(const V& a) const {return {x[0]-a.x[0],x[1]-a.x[1],x[2]-a.x[2]};}
    V cross(V b) const {return {x[1]*b.x[2]-x[2]*b.x[1],x[2]*b.x[0]-x[0]*b.x[2],x[0]*b.x[1]-x[1]*b.x[0]};}
    double dot(V b) const {return x[0]*b.x[0]+x[1]*b.x[1]+x[2]*b.x[2];}
};
struct Tri {
    V a,b,c;
    unsigned char pvc;
    double center(int axis) const {return a.x[axis]+b.x[axis]+c.x[axis];}
};
struct Box {
    double lo[3]={1e30,1e30,1e30},hi[3]={-1e30,-1e30,-1e30};
    void take(V p){for(int k=0;k<3;k++){lo[k]=min(lo[k],p.x[k]);hi[k]=max(hi[k],p.x[k]);}}
    double hit(V o,V inv,double best) const {
        double l=0,h=best;
        for(int k=0;k<3;k++){
            double a=(lo[k]-o.x[k]-1e-10)*inv.x[k], b=(hi[k]-o.x[k]+1e-10)*inv.x[k];
            l=max(l,min(a,b));h=min(h,max(a,b));
        }
        return l<=h?l:INFINITY;
    }
};
struct Node {Box box; int beg,end,left=-1,right=-1;};
struct Mesh {
    vector<Tri> tri;
    vector<Node> nodes;
    static constexpr int bins=12;
    struct Bin {
        Box box;
        int count=0;
        void merge(const Bin& b){
            if(!b.count)return;
            count+=b.count;
            for(int k=0;k<3;k++){
                box.lo[k]=min(box.lo[k],b.box.lo[k]);
                box.hi[k]=max(box.hi[k],b.box.hi[k]);
            }
        }
        double cost() const {
            if(!count)return 0.;
            double x=box.hi[0]-box.lo[0],y=box.hi[1]-box.lo[1],z=box.hi[2]-box.lo[2];
            return count*(x*y+y*z+z*x);
        }
    };
    // 用三轴分桶的表面积估计分割代价，避免长标线跨越两侧子树。
    int split(int beg,int end) {
        Box centers;
        for(int j=beg;j<end;j++)centers.take({tri[j].center(0),tri[j].center(1),tri[j].center(2)});
        double best=INFINITY,cut=0.;
        int axis=-1;
        for(int k=0;k<3;k++){
            double extent=centers.hi[k]-centers.lo[k];
            if(extent<1e-10)continue;
            Bin groups[bins];
            for(int i=beg;i<end;i++){
                const Tri& t=tri[i];
                Bin& b=groups[clamp(int(bins*(t.center(k)-centers.lo[k])/extent),0,bins-1)];
                b.box.take(t.a); b.box.take(t.b); b.box.take(t.c);
                ++b.count;
            }
            Bin left,right;
            double suffix[bins];
            for(int i=bins-1;i>0;i--){
                right.merge(groups[i]);
                suffix[i]=right.cost();
            }
            for(int i=1;i<bins;i++){
                left.merge(groups[i-1]);
                const double cost=left.cost()+suffix[i];
                if(left.count && left.count<end-beg && cost<best){
                    best=cost;axis=k;cut=centers.lo[k]+extent*i/bins;
                }
            }
        }
        if(axis>=0){
            int mid=partition(tri.begin()+beg,tri.begin()+end,[&](const Tri& t){
                return t.center(axis)<cut;
            })-tri.begin();
            if(mid>beg && mid<end)return mid;
        }
        return (beg+end)/2;
    }
    int build(int beg,int end){
        int idx=nodes.size(); nodes.emplace_back();
        Node n; n.beg=beg;n.end=end;
        for(int j=beg;j<end;j++){auto &t=tri[j];n.box.take(t.a);n.box.take(t.b);n.box.take(t.c);}
        if(end-beg>6){
            int mid=split(beg,end);
            n.left=build(beg,mid);n.right=build(mid,end);
        }else for(int j=beg;j<end;j++){auto &t=tri[j];t.b=t.b-t.a;t.c=t.c-t.a;}
        nodes[idx]=n;
        return idx;
    }
    void trace(int i,const V& o,const V& d,const V& inv,double& best,unsigned char& pvc)const{
        const Node& n=nodes[i];
        if(n.left<0){
            for(int j=n.beg;j<n.end;j++){
                auto &t=tri[j];
                V p=d.cross(t.c),s=o-t.a;
                double det=t.b.dot(p);
                if(abs(det)<1e-15)continue;
                double u=s.dot(p)/det;
                if(u< -1e-10||u>1.+1e-10)continue;
                V q=s.cross(t.b); double v=d.dot(q)/det;
                if(v< -1e-10||v+u>1.+1e-10)continue;
                double dist=t.c.dot(q)/det;
                if(dist>1e-6&&dist<best){best=dist;pvc=t.pvc;}
            }
            return;
        }
        int a=n.left,b=n.right;
        double l=nodes[a].box.hit(o,inv,best),r=nodes[b].box.hit(o,inv,best);
        if(l>r){swap(l,r);swap(a,b);}
        if(l<best)trace(a,o,d,inv,best,pvc);
        if(r<best)trace(b,o,d,inv,best,pvc);
    }
};
extern "C" Mesh* buildMesh(const V* coords,const unsigned char* tags,int n){
    Mesh* m=new Mesh; m->tri.reserve(n);m->nodes.reserve(n/2+1);
    for(int i=0;i<n;i++)m->tri.push_back({coords[3*i],coords[3*i+1],coords[3*i+2],tags[i]});
    m->build(0,n);return m;
}
extern "C" void freeMesh(Mesh* m){delete m;}
extern "C" void traceMesh(const Mesh* m,const V* origins,const V* dirs,int n,double* dist,unsigned char* pvc){
    #pragma omp parallel for schedule(dynamic,128) num_threads(4) if(n>=1024)
    for(int i=0;i<n;i++){
        V inv;
        for(int k=0;k<3;k++){double d=dirs[i].x[k];inv.x[k]=abs(d)<1e-28?1e30:1./d;}
        dist[i]=INFINITY;pvc[i]=0;
        m->trace(0,origins[i],dirs[i],inv,dist[i],pvc[i]);
    }
}
