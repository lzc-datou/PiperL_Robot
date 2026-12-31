// Fuse boxes from independent detectors, with one vote per detector.
// Use double, stable sorting and separate multiply / add (-ffp-contract=off).
#include <algorithm>
#include <cstdint>
#include <cmath>
#include <vector>
#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API __attribute__((visibility("default")))
#endif

namespace {
struct Detection {
    const double* b;
    uint64_t source;
};
struct Cluster {
    double coord[4], score, cls;
    uint64_t mask;
};
inline double iou(const double* u,const double* v) {
    double w=std::min(u[2],v[2])-std::max(u[0],v[0]);
    if(w<=0.)return 0.;
    double h=std::min(u[3],v[3])-std::max(u[1],v[1]);
    if(h<=0.)return 0.;
    double overlap=w*h;
    double aa=(u[2]-u[0])*(u[3]-u[1]);
    double ab=(v[2]-v[0])*(v[3]-v[1]);
    return overlap/std::max(aa+ab-overlap,1.e-12);
}
}
extern "C" API int steady_merge(const double* data,const int32_t* counts,
                               int models,int n,double* output) {
    if(models<1 || models>64 || n<0)return -1;
    try {
        std::vector<Detection> raw;
        raw.reserve(n);
        int pos=0;
        for(int i=0;i<models;++i){
            if(counts[i]<0 || counts[i]>n-pos)return -1;
            uint64_t src=uint64_t(1)<<i;
            for(int j=0;j<counts[i];++j,++pos){
                const double* b=data+6*pos;
                for(int c=0;c<6;++c)if(!std::isfinite(b[c]))return -1;
                if((b[5]!=0. && b[5]!=1.) || b[4]<0. || b[4]>1.00001)return -1;
                raw.push_back({b,src});
            }
        }
        if(pos!=n)return -1;
        std::stable_sort(raw.begin(),raw.end(),[](const Detection& a,const Detection& b){
            return a.b[4]>b.b[4];
        });
        std::vector<Cluster> means;
        means.reserve(n);
        for(auto r:raw){
            const double* a=r.b;
            const double score=a[4];
            double best=0.;
            Cluster* found=nullptr;
            for(auto& e:means){
                if(e.cls!=a[5] || (r.source&e.mask))continue;
                double z=iou(a,e.coord);
                if(z>=.55 && z>best){found=&e;best=z;}
            }
            if(!found){
                means.push_back({{a[0],a[1],a[2],a[3]},score,a[5],r.source});
            } else {
                auto& e=*found;
                double total=e.score+score;
                if(total<=0.)return -1;
                for(int i=0;i<4;++i)e.coord[i]=(e.score*e.coord[i]+score*a[i])/total;
                e.mask|=r.source;
                e.score=total;
            }
        }
        for(auto& e:means)e.score/=models;
        std::stable_sort(means.begin(),means.end(),[](const Cluster& x,const Cluster& y){
            return x.score>y.score;
        });
        int used=0;
        for(auto& e:means){
            if(e.score<.25)break;
            if(!(e.coord[2]>e.coord[0] && e.coord[3]>e.coord[1]))continue;
            bool keep=true;
            for(int j=0;j<used;++j)if(iou(e.coord,output+6*j)>.70){keep=false;break;}
            if(!keep)continue;
            double* item=output+6*used++;
            for(int j=0;j<4;++j)item[j]=e.coord[j];
            item[4]=e.score;
            item[5]=e.cls;
        }
        return used;
    } catch (...) {return -2;}
}
