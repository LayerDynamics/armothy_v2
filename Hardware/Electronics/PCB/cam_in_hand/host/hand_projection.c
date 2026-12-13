// Optional host accelerator for OpenCV pinhole (4/5 terms) and fisheye.
// All lengths in mm. First source wins equal depth, as in stable lexsort.
#include <math.h>
#include <stdint.h>
#include <stdlib.h>

// Pack live stereo pixels in raster order. Keep space for the ToF tail
// separate from capacity, which is an upper bound for stereo alone.
int pack_cloud_v1(int size, int capacity, const double *base,
                  const uint8_t *live, const uint8_t *jaw, const float *confidence,
                  float *points, int32_t *indices, float *scores) {
    int n = 0;
    for (int i = 0; i < size; ++i) {
        if (!live[i] || jaw[i]) continue;
        const double *p = base + 3*i;
        if (!isfinite(p[0]) || !isfinite(p[1]) || !isfinite(p[2])) continue;
        if (n >= capacity) return -1;
        for (int j = 0; j < 3; ++j) points[3*n+j] = (float)p[j];
        indices[n] = i;
        scores[n++] = confidence[i];
    }
    return n;
}

static int compare_radius(const void *a, const void *b) {
    double x=*(const double *)a, y=*(const double *)b;
    return (x>y)-(x<y);
}

// Radii entering the grouped buffer are finite and nonnegative. Select the
// upper middle element in place. Cap partition work on adversarial orders.
static double median_radius(double *a, int n) {
    const int k=n/2;
    int lo=0, hi=n-1, budget=6*n;
    while (lo<hi) {
        budget-=hi-lo+1;
        if (budget<0) {
            qsort(a+lo,hi-lo+1,sizeof(*a),compare_radius);
            break;
        }
        double pivot=a[(lo+hi)/2];
        int i=lo, j=hi;
        while (i<=j) {
            while (a[i]<pivot) ++i;
            while (a[j]>pivot) --j;
            if (i<=j) {
                double tmp=a[i];
                a[i++]=a[j];
                a[j--]=tmp;
            }
        }
        if (k<=j) hi=j;
        else if (k>=i) lo=i;
        else break;
    }
    if (n%2) return a[k];
    double lower=a[0];
    for (int i=1;i<k;++i) if (a[i]>lower) lower=a[i];
    return (lower+a[k])/2;
}

int zone_medians_v1(double *grouped, int capacity, const int32_t *counts,
                    const uint8_t *keep, int zones, double *medians) {
    int offset=0;
    for (int j=0;j<zones;++j) {
        int n=counts[j];
        if (n<0 || n>capacity-offset || (keep[j] && !n)) return -1;
        medians[j]=keep[j] ? median_radius(grouped+offset,n) : NAN;
        offset+=n;
    }
    return 0;
}

// OpenCV StereoBM returns signed disparities in sixteenths of a pixel.
// The lower half of the input is the horizontally mirrored reverse match.
// Keep original support checks in both directions and round ties to even.
static void reciprocal_rows(const int16_t *maps, int w, int h, int n, int stride,
                   const uint8_t *left, const uint8_t *right, const uint8_t *jaw,
                   float *u, int16_t *accepted, float *confidence) {
    for (int y=0; y<h; ++y) {
        int row=y*w;
        const int16_t *forward=maps+y*stride;
        const int16_t *reverse=maps+(h+y)*stride+w-1;
        for (int x=0; x<w; ++x) {
            int i=row+x, d=forward[x];
            float q=x-d*(1.f/16);
            u[i]=q;
            accepted[i]=0;
            confidence[i]=0;
            if (d<=0 || jaw[i] || !left[i]) continue;
            int j=(int)nearbyintf(q);
            if (j<0 || j>=w || !right[row+j]) continue;
            int r=reverse[-j];
            if (r<=0 || r>16*n) continue;
            int back=(int)nearbyintf(j+r*(1.f/16));
            if (back>=w || !left[row+back]) continue;
            float err=fabsf((d-r)*(1.f/16));
            if (err<=1.f) {
                accepted[i]=(int16_t)d;
                confidence[i]=1.f/(1.f+err);
            }
        }
    }
}

void reciprocal_v1(const int16_t *maps, int w, int h, int n,
                   const uint8_t *left, const uint8_t *right, const uint8_t *jaw,
                   float *u, int16_t *accepted, float *confidence) {
    reciprocal_rows(maps,w,h,n,w,left,right,jaw,u,accepted,confidence);
}

// The raw StereoBM output includes n replicated search columns per row.
void reciprocal_padded_v1(const int16_t *maps, int w, int h, int n,
                          const uint8_t *left, const uint8_t *right, const uint8_t *jaw,
                          float *u, int16_t *accepted, float *confidence) {
    reciprocal_rows(maps+n,w,h,n,w+n,left,right,jaw,u,accepted,confidence);
}

void xyz_v1(const int16_t *accepted, const float *unit, int count,
            float *xyz, float *confidence) {
    for (int i=0; i<count; ++i) {
        float d=accepted[i]*(1.f/16);
        int p=i*3;
        float z=d>0 ? unit[p+2]/d : NAN;
        if (!(z>0 && isfinite(z))) {
            xyz[p]=xyz[p+1]=xyz[p+2]=NAN;
            confidence[i]=0;
        } else {
            xyz[p]=unit[p]/d;
            xyz[p+1]=unit[p+1]/d;
            xyz[p+2]=z;
        }
    }
}

typedef struct { double u,v,z; int cell; } Sample;

static inline int project_one(const double *xyz, const double *m, const double *k,
                              const double *d, int fish, Sample *uvz) {
        double z=m[8]*xyz[0]+m[9]*xyz[1]+m[10]*xyz[2]+m[11];
        if (!(z>0 && isfinite(z))) return 0;
        double inv=1.0/z;
        double x=(m[0]*xyz[0]+m[1]*xyz[1]+m[2]*xyz[2]+m[3])*inv;
        double y=(m[4]*xyz[0]+m[5]*xyz[1]+m[6]*xyz[2]+m[7])*inv;
        double r2=x*x+y*y, a, b;
        if (fish) {
            double r=sqrt(r2), t=atan(r), t2=t*t;
            double scale=r>1e-8 ? t*(1+t2*(d[0]+t2*(d[1]+t2*(d[2]+t2*d[3]))))/r : 1;
            a=x*scale;
            b=y*scale;
        } else {
            double radial=1+d[0]*r2+d[1]*r2*r2+d[4]*r2*r2*r2;
            a=x*radial+2*d[2]*x*y+d[3]*(r2+2*x*x);
            b=y*radial+d[2]*(r2+2*y*y)+2*d[3]*x*y;
        }
        *uvz=(Sample){k[0]*a+k[2], k[4]*b+k[5], z, -1};
        return 1;
}

static inline int tie(const Sample *q, int step, int axis, double low, double dz) {
    for (int i=-1; i<=1; i+=2) {
        const Sample *p=q+i*step;
        if (p->cell<0 || fabs(p->z-q->z)>dz ||
            fabs((axis?p->v:p->u)-low-i-.5)>.1 ||
            fabs(axis?p->u-q->u:p->v-q->v)>.1) return 0;
    }
    return 1;
}

// As in fusion._stable_cells, retain the original spread and mask veto
// before choosing a single pixel per sample, then recheck final spread.
int project_stable_v1(const double *xyz, int32_t n, const double *m,
                      const double *k, const double *d, int fish, int w,int h,
                      const uint8_t *mask, double spread, int32_t *out,
                      double *near_z, double *far_z, int cols) {
    if (cols<=0 || n<=0 || n%cols) return 1;
    Sample *buf=malloc((size_t)n*sizeof(*buf));
    if (!buf) return 1;
    for (int j=0;j<w*h;j++) { near_z[j]=INFINITY; far_z[j]=-INFINITY; }
    for (int i=0;i<n;i++) {
        Sample *q=buf+i;
        q->cell=-1;
        if (!project_one(xyz+3*i,m,k,d,fish,q)) continue;
        double u=nearbyint(q->u),v=nearbyint(q->v);
        if (!(u>=0 && u<w && v>=0 && v<h)) continue;
        int j=(int)v*w+(int)u;
        if (mask[j]) continue;
        q->cell=j;
        if (q->z<near_z[j]) near_z[j]=q->z;
        if (q->z>far_z[j]) far_z[j]=q->z;
    }
    for (int i=0;i<n;i++) {
        int j=buf[i].cell;
        if (j>=0 && far_z[j]-near_z[j]>spread) buf[i].cell=-1;
    }
    double dz=fmin(1.,spread);
    for (int i=0;i<n;i++) {
        Sample *q=buf+i;
        if (q->cell<0) continue;
        double x=floor(q->u), y=floor(q->v);
        int j=q->cell;
        if (x>=0 && fabs(q->u-x-.5)<=.1 && i%cols && (i+1)%cols &&
            tie(q,1,0,x,dz)) j+=(int)x-j%w;
        if (y>=0 && fabs(q->v-y-.5)<=.1 && i>=cols && i<n-cols &&
            tie(q,cols,1,y,dz)) j+=((int)y-j/w)*w;
        if (!mask[j] && far_z[j]-near_z[j]<=spread &&
            q->z-near_z[j]<=spread && far_z[j]-q->z<=spread) q->cell=j;
    }
    for (int i=0;i<n;i++) {
        int j=buf[i].cell;
        if (j<0) continue;
        double z=buf[i].z;
        if (out[j]<0) { out[j]=i; near_z[j]=far_z[j]=z; }
        else {
            if (z<near_z[j]) { near_z[j]=z; out[j]=i; }
            if (z>far_z[j]) far_z[j]=z;
        }
    }
    free(buf);
    for (int j=0;j<w*h;j++)
        if (out[j]>=0 && far_z[j]-near_z[j]>spread) out[j]=-1;
    return 0;
}

void project_hand_v1(const double *xyz, int32_t n, const double *m,
                     const double *k, const double *d, int fish,
                     int w, int h, const uint8_t *mask, double spread,
                     int32_t *out, double *near_z, double *far_z) {
    for (int32_t i=0; i<n; i++, xyz+=3) {
        Sample q;
        if (!project_one(xyz,m,k,d,fish,&q)) continue;
        double u=nearbyint(q.u), v=nearbyint(q.v), z=q.z;
        if (!(u>=0 && u<w && v>=0 && v<h)) continue;
        int j=(int)v*w+(int)u;
        if (mask[j]) continue;
        if (out[j]<0) {
            near_z[j]=far_z[j]=z;
            out[j]=i;
        } else {
            if (z<near_z[j]) { near_z[j]=z; out[j]=i; }
            if (z>far_z[j]) far_z[j]=z;
        }
    }
    for (int j=0; j<w*h; j++)
        if (out[j]>=0 && far_z[j]-near_z[j]>spread) out[j]=-1;
}

// Bin transformed scene points in the sensor's own rectified grid.
// counts starts at zero. For ToF, place accepted radii contiguously per
// zone so the caller can select exact middle values without a global sort.
void project_grid_v2(const double *xyz, int32_t n, const double *m,
                     const double *k, int w, int h, const uint8_t *valid,
                     int range, int32_t *counts, double *low, double *high,
                     int32_t *ids, double *radii, double *grouped, double *sums) {
    int used=0;
    for (int i=0; i<n; ++i, xyz+=3) {
        double z=m[8]*xyz[0]+m[9]*xyz[1]+m[10]*xyz[2]+m[11];
        if (!(z>0 && isfinite(z))) continue;
        double x=m[0]*xyz[0]+m[1]*xyz[1]+m[2]*xyz[2]+m[3];
        double y=m[4]*xyz[0]+m[5]*xyz[1]+m[6]*xyz[2]+m[7];
        double u=nearbyint((k[0]*x+k[1]*y+k[2]*z)/z);
        double v=nearbyint((k[3]*x+k[4]*y+k[5]*z)/z);
        if (!(u>=0 && u<w && v>=0 && v<h)) continue;
        int j=(int)v*w+(int)u;
        if (!valid[j]) continue;
        double r=sqrt(x*x+y*y+z*z);
        if (!isfinite(r)) continue;
        for (int axis=0; axis<3; axis++) sums[3*j+axis]+=xyz[axis];
        if (counts[j]++==0) low[j]=high[j]=r;
        else {
            if (r<low[j]) low[j]=r;
            if (r>high[j]) high[j]=r;
        }
        if (range) { ids[used]=j; radii[used++]=r; }
    }
    if (range) {
        // At most 54 x 42 zones, checked by caller.
        int32_t cursor[54*42];
        int start=0;
        for (int j=0; j<w*h; j++) {
            cursor[j]=start;
            start+=counts[j];
        }
        for (int i=0; i<used; i++) grouped[cursor[ids[i]]++]=radii[i];
    }
}


// OH4 rectified pinhole only. Match OpenCV rounding in full VGA coordinates
// before the center crop. RGB scatter retains the last equal-depth sample.
void project_rgb_v1(const double *base, const uint8_t *mask, int n,
                    const double *r, const double *k, int32_t *index, double *near_z) {
    for (int i=0; i<n; ++i, base+=3) {
        if (mask[i]) continue;
        double x=base[0]-r[3], y=base[1]-r[7], z=base[2]-r[11];
        double depth=x*r[2]+y*r[6]+z*r[10];
        if (!(depth>0) || !isfinite(depth)) continue;
        double inv=1.0/depth;
        double u=nearbyint((x*r[0]+y*r[4]+z*r[8])*inv*k[0]+k[2]);
        double v=nearbyint((x*r[1]+y*r[5]+z*r[9])*inv*k[4]+k[5]);
        if (!(u>=160 && u<480 && v>=120 && v<360)) continue;
        int pixel=((int)v-120)*320+(int)u-160;
        if (depth<=near_z[pixel]) {
            index[pixel]=i;
            near_z[pixel]=depth;
        }
    }
}


// Fixed-camera history. Retain hidden points only for the display lifetime.
// The separate live mask determines which samples can enter the measured cloud.
void scene_update_v1(int n, double t, double keep, const double *xyz, const float *left,
                     double *history, float *depth, double *stamp, uint8_t *live,
                     double *prior, double *age, float *delta) {
    for (int i=0; i<n; ++i) {
        float z=left[3*i+2];
        double elapsed=t-stamp[i];
        int recent=elapsed<=keep;
        prior[i]=recent ? elapsed : NAN;
        live[i]=isfinite(z) && z>0;
        age[i]=live[i] ? 0 : prior[i];
        delta[i]=live[i] && recent ? z-depth[i] : NAN;
        if (live[i]) {
            stamp[i]=t;
            depth[i]=z;
            for (int j=3*i; j<3*i+3; ++j) history[j]=xyz[j];
        } else if (!recent) {
            for (int j=3*i; j<3*i+3; ++j) history[j]=NAN;
        }
    }
}
