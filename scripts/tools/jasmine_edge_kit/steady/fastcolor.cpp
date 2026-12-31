// Extract 138 colour and shade features from each 32x32 BGR crop.
// Compile with -O3 -ffp-contract=off. The interpolation weights for NumPy's
// scalar and vector percentile paths have different floating point precision.
#include <algorithm>
#include <cmath>
#include <cstdint>
#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API __attribute__((visibility("default")))
#endif

namespace {
constexpr int K=1024;
struct Region {
    int idx[K], n;
    Region():n(0){}
    void add(int j){idx[n++]=j;}
};
struct Grid {
    Region body,core,belt;
    int sectors[K];
    Grid(){
        for(int j=0;j<K;++j){
            const int x=2*(j%32)-31,y=2*(j/32)-31,r=x*x+y*y;
            if(r>0.86*0.86*1024.)continue;
            body.add(j);
            sectors[j]=0;
            if(r<=.52*.52*1024.){core.add(j); continue;}
            belt.add(j);
            sectors[j]=(x>=std::abs(y)?1:0)|(-x>=std::abs(y)?2:0)|
                       (y>=std::abs(x)?4:0)|(-y>=std::abs(x)?8:0);
        }
    }
};
const Grid grid;
inline float median(float* a,int n){
    const int k=n/2;
    std::nth_element(a,a+k,a+n);
    if(n%2)return a[k];
    return .5f*(*std::max_element(a,a+k)+a[k]);
}
inline float p90(float* a,int n){
    float v=.9f*(n-1);
    int k=static_cast<int>(v);
    float t=v-k;
    std::nth_element(a,a+k,a+n);
    float lo=a[k],hi=*std::min_element(a+k+1,a+n);
    return t<.5f?lo+(hi-lo)*t:hi-(hi-lo)*(1.f-t);
}
inline float quantile(float* a,int n,double p,int start,int end){
    double v=p*(n-1);
    int k=static_cast<int>(v);
    double t=v-k;
    std::nth_element(a+start,a+k,a+end);
    float lo=a[k],hi=*std::min_element(a+k+1,a+end);
    return static_cast<float>(t<.5?lo+(hi-lo)*t:hi-(hi-lo)*(1.-t));
}
inline void ratio(float r,float g,float b,float* dst){
    dst[0]=(g-r)/std::max(g+r,.0001f);
    dst[1]=(g-b)/std::max(g+b,.0001f);
    dst[2]=(2.f*g-r-b)/std::max(g+r+b,.0001f);
}
void one(const uint8_t* pix,const float* white,float* out){
    float z[K][8],shade[K][6],light[K],a[K];
    Region inner,outer,whole,valid;
    for(int i=0;i<grid.body.n;++i){
        const int j=grid.body.idx[i];
        const float r=pix[3*j+2],g=pix[3*j+1],b=pix[3*j];
        const float nr=r/white[0],ng=g/white[1],nb=b/white[2];
        float l=(nr+ng+nb)/3.f;
        light[j]=a[i]=l;
        float hi=std::max(nr,std::max(ng,nb)),lo=std::min(nr,std::min(ng,nb));
        float chroma=(hi-lo)/(hi+.04f),sat=(hi-lo)/std::max(hi,1.e-5f);
        if(l>.08f && r+g+b>36.f && sat<.53f)valid.add(j);
        float den=nr+ng+nb+.06f,raw=r+g+b+12.f;
        float R=nr/den,G=ng/den,B=nb/den;
        float* t=z[j];
        t[0]=G-R;t[1]=G-B;t[2]=.5f*(R+G)-B;t[3]=2.f*G-B-R;
        t[4]=l;t[5]=chroma;t[6]=g/raw-r/raw;t[7]=g/raw-b/raw;
        ratio(r,g,b,shade[j]);ratio(nr,ng,nb,shade[j]+3);
    }
    float cut=std::max(.16f,.53f*p90(a,grid.body.n));
    for(int i=0;i<grid.body.n;++i){
        const int j=grid.body.idx[i];
        if(light[j]>=cut && z[j][5]<.56f){
            whole.add(j);
            (grid.sectors[j]?outer:inner).add(j);
        }
    }
    out[88]=static_cast<float>(inner.n)/grid.core.n;
    out[89]=static_cast<float>(outer.n)/grid.belt.n;
    for(int k=0;k<2;++k){
        const Region& local=k?outer:inner;
        const Region& reg=local.n>=8?local:(whole.n>=8?whole:grid.core);
        const int n=reg.n,h=(n-1)/2;
        float* m=out+k*40;
        for(int c=0;c<8;++c)m[c]=m[c+8]=0.f;
        for(int i=0;i<n;++i){
            auto row=z[reg.idx[i]];
            for(int c=0;c<8;++c)m[c]+=row[c];
        }
        for(int c=0;c<8;++c)m[c]/=n;
        for(int i=0;i<n;++i){
            auto row=z[reg.idx[i]];
            for(int c=0;c<8;++c){
                float d=row[c]-m[c];
                m[c+8]+=d*d;
            }
        }
        for(int c=0;c<8;++c){
            m[c+8]=std::sqrt(m[c+8]/n);
            for(int i=0;i<n;++i)a[i]=z[reg.idx[i]][c];
            m[c+24]=quantile(a,n,.5,0,n);
            m[c+16]=quantile(a,n,.15,0,h+1);
            m[c+32]=quantile(a,n,.85,h+1,n);
        }
    }
    for(int c=0;c<8;++c)out[80+c]=out[c]-out[c+40];
    const Region& all=valid.n<12?grid.core:valid;
    for(int i=0;i<all.n;++i)a[i]=light[all.idx[i]];
    float thresh=median(a,all.n);
    Region center,low,high,side[4];
    for(int i=0;i<all.n;++i){
        int j=all.idx[i];
        if(!grid.sectors[j])center.add(j);
        if(light[j]<=thresh)low.add(j);
        if(light[j]>=thresh)high.add(j);
        for(int s=0;s<4;++s)if(grid.sectors[j]&(1<<s))side[s].add(j);
    }
    auto med=[&](const Region& r,int c){
        const Region& reg=r.n<8?all:r;
        for(int i=0;i<reg.n;++i)a[i]=shade[reg.idx[i]][c];
        return median(a,reg.n);
    };
    for(int c=0;c<6;++c){
        float* s=out+90+c;
        s[0]=med(all,c);s[6]=med(center,c);
        s[12]=med(low,c);s[18]=med(high,c);
        s[24]=s[12]-s[18];
        float mx=-1.e8f,mn=1.e8f;
        for(int k=0;k<4;++k){float y=med(side[k],c);mx=std::max(mx,y);mn=std::min(mn,y);}
        s[30]=mx;s[36]=mx-mn;s[42]=mx-s[6];
    }
}
}
extern "C" API void steady_colour(const uint8_t* pix,const float* white,float* out,int n){
    for(int i=0;i<n;++i)one(pix+i*3072,white,out+138*i);
}
