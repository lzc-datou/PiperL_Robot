// Perspective-correct z-buffer for the off-line D405 fixture. No segmentation/ID output.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

struct Vertex { float x,y,iz,l; };
constexpr int w=640, h=480;

#if defined(__x86_64__) && defined(__GNUC__)
#include <immintrin.h>
// Same operation order as the scalar reference. Do not fuse multiply/add or
// use approximate reciprocals: both can flip edge pixels and quantized depth.
__attribute__((target("avx2")))
static void rows8(const Vertex &a, const Vertex &b, const Vertex &c,
                  int x0, int x1, int y0, int y1, float inv,
                  const float* albedo, float* zbuf, uint8_t* bgr) {
  const auto one = _mm256_set1_ps(1.f);
  const auto bx = _mm256_set1_ps(b.x-a.x), by = _mm256_set1_ps(b.y-a.y);
  const auto cx = _mm256_set1_ps(c.x-a.x), cy = _mm256_set1_ps(c.y-a.y);
  const auto inv8 = _mm256_set1_ps(inv);
  const auto min_barycentric = _mm256_set1_ps(-.0001f);
  const auto limit = _mm256_set1_ps(float(x1));
  const auto xstep = _mm256_set1_ps(8.f);
  const auto uv0 = _mm256_setr_ps(x0,x0+1,x0+2,x0+3,x0+4,x0+5,x0+6,x0+7);
  for(int y=y0; y<=y1; ++y) {
    const auto yd = _mm256_set1_ps(float(y)-a.y);
    const auto ycx = _mm256_mul_ps(yd,cx);
    const auto ybx = _mm256_mul_ps(yd,bx);
    auto xv = uv0;
    for(int x=x0; x<=x1; x+=8, xv=_mm256_add_ps(xv,xstep)) {
      auto xd = _mm256_sub_ps(xv,_mm256_set1_ps(a.x));
      auto u = _mm256_mul_ps(_mm256_sub_ps(_mm256_mul_ps(xd,cy),ycx),inv8);
      auto v = _mm256_mul_ps(_mm256_sub_ps(ybx,_mm256_mul_ps(xd,by)),inv8);
      auto s = _mm256_sub_ps(_mm256_sub_ps(one,u),v);
      auto low = _mm256_min_ps(s,_mm256_min_ps(u,v));
      auto take = _mm256_cmp_ps(low,min_barycentric,_CMP_GE_OQ);
      if(x+7>x1) take = _mm256_and_ps(take,_mm256_cmp_ps(xv,limit,_CMP_LE_OQ));
      if(!_mm256_movemask_ps(take)) continue;
      int i=y*w+x;
      // Load only the valid lanes at the right-hand edge of a scanline.
      auto old = (x+7<w) ? _mm256_loadu_ps(zbuf+i) :
                           _mm256_maskload_ps(zbuf+i,_mm256_castps_si256(take));
      const auto ab = _mm256_add_ps(_mm256_mul_ps(_mm256_set1_ps(a.iz),s),
                                    _mm256_mul_ps(_mm256_set1_ps(b.iz),u));
      auto denom = _mm256_add_ps(ab,_mm256_mul_ps(_mm256_set1_ps(c.iz),v));
      auto depth = _mm256_div_ps(one,_mm256_blendv_ps(one,denom,take));
      take = _mm256_and_ps(take,_mm256_cmp_ps(depth,old,_CMP_LT_OQ));
      int mask = _mm256_movemask_ps(take);
      if(!mask) continue;
      _mm256_maskstore_ps(zbuf+i,_mm256_castps_si256(take),depth);
      if(!bgr) continue;
      auto fill = _mm256_add_ps(_mm256_mul_ps(_mm256_set1_ps(a.l),s),_mm256_mul_ps(_mm256_set1_ps(b.l),u));
      auto gain = _mm256_add_ps(fill,_mm256_mul_ps(_mm256_set1_ps(c.l),v));
      __m256i packed=_mm256_setzero_si256();
      for(int k=2;k>=0;--k) {
        auto scaled = _mm256_mul_ps(_mm256_set1_ps(albedo[k]),gain);
        auto clamped = _mm256_min_ps(_mm256_set1_ps(255.f),_mm256_max_ps(_mm256_setzero_ps(),scaled));
        packed = _mm256_or_si256(_mm256_slli_epi32(packed,8),_mm256_cvttps_epi32(clamped));
      }
      _mm256_maskstore_epi32(reinterpret_cast<int*>(bgr)+i, _mm256_castps_si256(take), packed);
    }
  }
}
#endif

// Four-byte BGRX pixels allow masked writes to the winning lanes without
// touching neighbours or changing triangle order. A null target requests Z only.
extern "C" void raster4(const float* xyz, const float* normals, int count,
                       const int* faces, int nfaces, const float* t, const float* k,
                       const float* albedo, float* zbuf, uint8_t* bgr) {
  std::vector<Vertex> vs(count);
  for (int i=0; i<count; ++i) {
    const auto p=xyz+3*i;
    auto transform = [&](int j) {
      return t[j]*p[0]+t[j+1]*p[1]+t[j+2]*p[2]+t[j+3];
    };
    float z=transform(8);
    Vertex& v=vs[i];
    v.iz=0;
    if (z<.005f) continue;
    float x=transform(0)/z, y=transform(4)/z;
    if (std::abs(x)>2 || std::abs(y)>2) continue;
    float r=x*x+y*y, a=1+r*(k[4]+r*(k[5]+r*k[8]));
    v.x=k[2]+k[0]*(x*a+2*k[6]*x*y+k[7]*(r+2*x*x));
    v.y=k[3]+k[1]*(y*a+2*k[7]*x*y+k[6]*(r+2*y*y));
    v.iz=1.f/z;
    if (!bgr) continue;
    auto n=normals+3*i;
    auto dot = [&](int j) {return t[j]*n[0]+t[j+1]*n[1]+t[j+2]*n[2];};
    // Soft frontal fill plus an overhead light. Separate backface response on foliage.
    float light=-.38f*dot(0)-.66f*dot(4)-.64f*dot(8);
    v.l=.68f+.40f*std::max(0.f,light)+.10f*std::max(0.f,-light);
  }
  for (int j=0; j<nfaces; ++j) {
    auto f=faces+3*j;
    const auto &a=vs[f[0]], &b=vs[f[1]], &c=vs[f[2]];
    if (std::min({a.iz,b.iz,c.iz})<=0) continue;
    // Only native depth is clipped to 0.50 m. Leave a conservative
    // 1 mm margin for the barycentric edge tolerance and rounding.
    if (!bgr && std::max({a.iz,b.iz,c.iz}) < 1.f/.501f) continue;
    const int x0=std::max(0,(int)std::ceil(std::min({a.x,b.x,c.x})));
    const int x1=std::min(w-1,(int)std::floor(std::max({a.x,b.x,c.x})));
    if (x1<x0) continue;
    const int y0=std::max(0,(int)std::ceil(std::min({a.y,b.y,c.y})));
    const int y1=std::min(h-1,(int)std::floor(std::max({a.y,b.y,c.y})));
    if (y1<y0) continue;
    const float bx=b.x-a.x, by=b.y-a.y, cx=c.x-a.x, cy=c.y-a.y;
    float det=bx*cy-by*cx;
    if (std::abs(det)<1e-9f) continue;
    float inv=1.f/det;
#if defined(__x86_64__) && defined(__GNUC__)
    if (x1-x0>=7 && __builtin_cpu_supports("avx2")) {
      rows8(a,b,c,x0,x1,y0,y1,inv,albedo,zbuf,bgr);
      continue;
    }
#endif
    for (int y=y0;y<=y1;y++) {
      for (int x=x0;x<=x1;x++) {
        float u=((x-a.x)*cy-(y-a.y)*cx)*inv;
        float v=((y-a.y)*bx-(x-a.x)*by)*inv;
        float s=1-u-v;
        if (std::min({s,u,v}) < -.0001f) continue;
        float z=1.f/(a.iz*s+b.iz*u+c.iz*v);
        int pix=y*w+x;
        if (z>=zbuf[pix]) continue;
        zbuf[pix]=z;
        if (bgr) {
          float gain=a.l*s+b.l*u+c.l*v;
          for(int i=0;i<3;i++)
            bgr[4*pix+i]=uint8_t(std::clamp(albedo[i]*gain,0.f,255.f));
        }
      }
    }
  }
}
