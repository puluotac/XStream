#include "cuda/mosaic_fusion.h"
#include <cuda_runtime.h>

namespace ct::cuda_mosaic
{
namespace
{
// Keep the same coordinate, interpolation and summation order as the CPU
// path. This translation unit is built without fast math or fused rounding.
__device__ float sample(const float *p,int i,int w,float a,float b,float c,float d)
{
    return a*p[i]+b*p[i+1]+c*p[i+w]+d*p[i+w+1];
}
__device__ float interpolate(float x,float y,double fraction)
{
    return float((1.-fraction)*double(x)+fraction*double(y));
}

template<bool Volume,bool Correct>
__global__ void add(Tile t,float *sum,float *weights,int *error)
{
    const int dx=blockIdx.x*blockDim.x+threadIdx.x;
    const int dy=blockIdx.y*blockDim.y+threadIdx.y;
    if (dx>=t.columns || dy>=t.rows) return;
    const int x=dx+t.x,y=dy+t.y,w=t.width;
    const double ox=x-t.center[0],oy=y-t.center[1],oz=t.center[2];
    const double hw=(w-1)*.5,hh=(t.height-1)*.5;
    const auto *a=t.m;
    double u,v,k;
    if (Volume) {
        double X=a[1]*oy+a[2]*oz+a[0]*ox;
        double Y=a[4]*oy+a[5]*oz+a[3]*ox;
        double Z=a[7]*oy+a[8]*oz+a[6]*ox;
        if (X*X+Y*Y>t.radiusSquared) return;
        if (Correct) {
            const double X0=X,Y0=Y,Z0=Z;
            const auto *p=t.coefficient;
            #pragma unroll
            for (int step=0;step<4;++step) {
                const double i=X/(w*.5),j=Y/(w*.5),z=Z/(t.height*.5);
                const double r2=i*i+j*j;
                const double xy=(p[0]+p[1]*z)*z+p[4]*r2;
                X=X0-i*xy;
                Y=Y0-j*xy;
                Z=Z0-(p[2]*z*z+(p[3]+p[5]*z)*r2);
            }
        }
        u=X+hw; v=Y+hw; k=Z+hh;
    } else {
        u=hw+a[1]*oy+a[2]*oz+a[0]*ox;
        v=hw+a[4]*oy+a[5]*oz+a[3]*ox;
        k=hh+oz*a[8];
    }
    if (k<0 || k>=t.height || u<0 || v<0 || u>=w-1 || v>=w-1) return;
    const int ix=int(u),iy=int(v),iz=int(k);
    const int pos=iy*w+ix;
    const float fx=float(u-ix),fy=float(v-iy);
    const float A=(1-fx)*(1-fy)*t.mask[pos], B=fx*(1-fy)*t.mask[pos+1];
    const float C=(1-fx)*fy*t.mask[pos+w], D=fx*fy*t.mask[pos+w+1];
    const float weight=A+B+C+D;
    if (weight<=0) return;
    const float wz=float(fmin(1.,fmin(k+1.,t.height-k)/t.axial));
    float grey;
    if (Volume) {
        const int next=min(iz+1,t.height-1);
        if (iz<t.first || next>t.last) {atomicExch(error,1); return;}
        const float lo=sample(t.planes[iz-t.first],pos,w,A,B,C,D);
        const float hi=sample(t.planes[next-t.first],pos,w,A,B,C,D);
        grey=lo+float(k-iz)*(hi-lo);
    } else {
        const float *p=t.planes[0];
        if (t.first==t.last) {
            grey=sample(p,pos,w,A,B,C,D);
        } else {
            const float *q=t.planes[1];
            grey=A*interpolate(p[pos],q[pos],t.fraction)
                +B*interpolate(p[pos+1],q[pos+1],t.fraction)
                +C*interpolate(p[pos+w],q[pos+w],t.fraction)
                +D*interpolate(p[pos+w+1],q[pos+w+1],t.fraction);
        }
    }
    const int out=y*t.stride+x;
    sum[out]+=wz*grey;
    weights[out]+=wz*weight;
}

__global__ void divide(float *sum,const float *weights,int n)
{
    const int i=blockDim.x*blockIdx.x+threadIdx.x;
    if (i<n) sum[i]=weights[i]>1.e-5f ? sum[i]/weights[i] : 0.f;
}
} // namespace

cudaError_t accumulate(const Tile &t,float *sum,float *weights,int *error,cudaStream_t stream)
{
    const dim3 threads(32,8),blocks((t.columns+31)/32,(t.rows+7)/8);
    if (t.correct) add<true,true><<<blocks,threads,0,stream>>>(t,sum,weights,error);
    else if (t.volume) add<true,false><<<blocks,threads,0,stream>>>(t,sum,weights,error);
    else add<false,false><<<blocks,threads,0,stream>>>(t,sum,weights,error);
    return cudaGetLastError();
}
cudaError_t normalize(float *sum,const float *weights,int length,cudaStream_t stream)
{
    divide<<<(length+255)/256,256,0,stream>>>(sum,weights,length);
    return cudaGetLastError();
}
} // namespace ct::cuda_mosaic
