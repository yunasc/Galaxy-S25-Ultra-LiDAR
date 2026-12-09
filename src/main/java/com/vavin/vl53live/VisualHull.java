package com.vavin.vl53live;

import java.util.*;

/** Bounded, metric silhouette carving. Unknown/out-of-frame pixels never vote background. */
final class VisualHull {
    static final int N=116;
    static final float STEP=.004f;
    static final class View {
        final SparseBundle.Camera camera;
        final int width,height;
        final byte[] mask;
        final double[] r0,r1,r2;
        View(SparseBundle.Camera c,int w,int h,byte[] mask){
            camera=c;width=w;height=h;this.mask=mask;
            r0=SparseBundle.rotate(c.q,new double[]{1,0,0});
            r1=SparseBundle.rotate(c.q,new double[]{0,1,0});
            r2=SparseBundle.rotate(c.q,new double[]{0,0,1});
        }
        // -1 unknown (outside image or behind camera), 0 background, 1 foreground.
        int vote(double x,double y,double z){
            x-=camera.t[0];y-=camera.t[1];z-=camera.t[2];
            double d=-(r2[0]*x+r2[1]*y+r2[2]*z);
            if(d<=.03)return -1;
            double u=camera.fx*(r0[0]*x+r0[1]*y+r0[2]*z)/d+camera.cx;
            double v=-camera.fy*(r1[0]*x+r1[1]*y+r1[2]*z)/d+camera.cy;
            int ix=(int)Math.round(u),iy=(int)Math.round(v);
            if(ix<2||iy<2||ix>=width-2||iy>=height-2)return -1;
            return mask[iy*width+ix]==0?0:1;
        }
    }
    static double[] target(List<SparseBundle.Camera> cameras){
        double[] p=null;
        List<double[]> rays=new ArrayList<>();
        for(SparseBundle.Camera c:cameras)rays.add(SparseBundle.rotate(c.q,new double[]{0,0,-1}));
        for(int iter=0;iter<4;iter++){
            double[][] a=new double[3][3];double[] b=new double[3];
            for(int k=0;k<cameras.size();k++){
                SparseBundle.Camera c=cameras.get(k);double[] d=rays.get(k);
                double w=1;
                if(p!=null){
                    double[] v=SparseBundle.sub(p,c.t);
                    double along=SparseBundle.dot(v,d);
                    double residual=Math.sqrt(Math.max(0,SparseBundle.dot(v,v)-along*along));
                    w=Math.min(1,.035/Math.max(1e-8,residual));
                    if(along<=.03)w*=.1;
                }
                for(int i=0;i<3;i++)for(int j=0;j<3;j++){
                    double m=w*((i==j?1:0)-d[i]*d[j]);a[i][j]+=m;b[i]+=m*c.t[j];
                }
            }
            p=SparseBundle.solve(a,b);if(p==null)return null;
        }
        return p;
    }
    static final class Grid {
        final double[] origin;
        final byte[] occupied;
        final int count;
        Grid(double[] origin,byte[] occupied,int count){this.origin=origin;this.occupied=occupied;this.count=count;}
        boolean contains(float x,float y,float z,int margin){
            int a=(int)Math.round((x-origin[0])/STEP),b=(int)Math.round((y-origin[1])/STEP),c=(int)Math.round((z-origin[2])/STEP);
            if(a< -margin||b< -margin||c< -margin||a>=N+margin||b>=N+margin||c>=N+margin)return false;
            for(int i=Math.max(0,a-margin);i<=Math.min(N-1,a+margin);i++)
                for(int j=Math.max(0,b-margin);j<=Math.min(N-1,b+margin);j++)
                    for(int k=Math.max(0,c-margin);k<=Math.min(N-1,c+margin);k++)
                        if(occupied[index(i,j,k)]!=0)return true;
            return false;
        }
    }
    private static int index(int x,int y,int z){return (x*N+y)*N+z;}
    static Grid carve(double[] center,List<View> views){
        if(views.size()<12)throw new IllegalArgumentException("Need at least 12 usable silhouettes");
        double minDot=1;
        for(View a:views)for(View b:views)minDot=Math.min(minDot,SparseBundle.dot(
            SparseBundle.unit(SparseBundle.sub(a.camera.t,center)),SparseBundle.unit(SparseBundle.sub(b.camera.t,center))));
        if(minDot>-.5)throw new IllegalArgumentException("Insufficient opposing viewpoints");
        double[] origin={center[0]-(N-1)*STEP*.5,center[1]-(N-1)*STEP*.5,center[2]-(N-1)*STEP*.5};
        byte[] field=new byte[N*N*N];
        int required=Math.max(8,(int)Math.ceil(views.size()*.65));
        int maxBad=Math.max(1,views.size()/10);
        for(int x=0;x<N;x++){
            if(Thread.currentThread().isInterrupted())throw new IllegalStateException("Cancelled");
            double px=origin[0]+x*STEP;
            for(int y=0;y<N;y++){
                double py=origin[1]+y*STEP;
                for(int z=0;z<N;z++){
                    double pz=origin[2]+z*STEP;int seen=0,bad=0;
                    for(View v:views){
                        int vote=v.vote(px,py,pz);
                        if(vote>=0){seen++;if(vote==0&&++bad>maxBad)break;}
                    }
                    if(seen>=required&&bad<=Math.max(1,seen/10))field[index(x,y,z)]=1;
                }
            }
        }
        // Keep only a dominant connected component, never an arbitrary union of room fragments.
        int[] queue=new int[field.length];int[] labels=new int[field.length];int label=0,best=0,bestCount=0,total=0;
        for(int start=0;start<field.length;start++)if(field[start]!=0&&labels[start]==0){
            int tail=1;queue[0]=start;labels[start]=++label;
            for(int i=0;i<tail;i++){
                int at=queue[i],x=at/(N*N),y=at/N%N,z=at%N;
                if(x>0)tail=enqueue(at-N*N,label,field,labels,queue,tail);
                if(x+1<N)tail=enqueue(at+N*N,label,field,labels,queue,tail);
                if(y>0)tail=enqueue(at-N,label,field,labels,queue,tail);
                if(y+1<N)tail=enqueue(at+N,label,field,labels,queue,tail);
                if(z>0)tail=enqueue(at-1,label,field,labels,queue,tail);
                if(z+1<N)tail=enqueue(at+1,label,field,labels,queue,tail);
            }
            total+=tail;if(tail>bestCount){bestCount=tail;best=label;}
        }
        if(bestCount<300||bestCount>field.length/5||bestCount<total*.75)
            throw new IllegalArgumentException("Empty, oversized or fragmented visual hull");
        for(int i=0;i<field.length;i++){
            boolean in=labels[i]==best;field[i]=(byte)(in?1:0);
            if(in){
                int x=i/(N*N),y=i/N%N,z=i%N;
                if(x<=1||y<=1||z<=1||x>=N-2||y>=N-2||z>=N-2)
                    throw new IllegalArgumentException("Object extends outside bounded reconstruction");
            }
        }
        if(!new Grid(origin,field,bestCount).contains((float)center[0],(float)center[1],(float)center[2],4))
            throw new IllegalArgumentException("Hull is not near the tracked target");
        return new Grid(origin,field,bestCount);
    }
    private static int enqueue(int at,int label,byte[] field,int[] labels,int[] queue,int tail){
        if(field[at]!=0&&labels[at]==0){labels[at]=label;queue[tail++]=at;}return tail;
    }
    // Marching tetrahedra on a lightly averaged binary field. No volumetric thickening.
    private static final int[][] CORNERS={{0,0,0},{1,0,0},{1,1,0},{0,1,0},{0,0,1},{1,0,1},{1,1,1},{0,1,1}};
    private static final int[][] TETS={{0,5,1,6},{0,1,2,6},{0,2,3,6},{0,3,7,6},{0,7,4,6},{0,4,5,6}};
    private static final class Builder{
        float[] data=new float[16384];int size;
        void triangle(float[] a,float[] b,float[] c,float[] inside){
            float ux=b[0]-a[0],uy=b[1]-a[1],uz=b[2]-a[2],vx=c[0]-a[0],vy=c[1]-a[1],vz=c[2]-a[2];
            float nx=uy*vz-uz*vy,ny=uz*vx-ux*vz,nz=ux*vy-uy*vx;
            float length=(float)Math.sqrt(nx*nx+ny*ny+nz*nz);if(length<1e-10)return;
            if(nx*(inside[0]-a[0])+ny*(inside[1]-a[1])+nz*(inside[2]-a[2])>0){float[] tmp=b;b=c;c=tmp;nx=-nx;ny=-ny;nz=-nz;}
            float shade=Math.min(1,Math.abs((nx*.3f+ny*.8f+nz*.5f)/length));
            if(size+12>data.length)data=Arrays.copyOf(data,data.length*2);
            for(float[] p:new float[][]{a,b,c}){for(float v:p)data[size++]=v;data[size++]=shade;}
        }
    }
    private static float[] interpolate(float[] a,float[] b,float va,float vb){
        float t=(.5f-va)/(vb-va);return new float[]{a[0]+(b[0]-a[0])*t,a[1]+(b[1]-a[1])*t,a[2]+(b[2]-a[2])*t};
    }
    static float[] mesh(Grid grid){
        float[] field=new float[grid.occupied.length];
        for(int x=1;x<N-1;x++)for(int y=1;y<N-1;y++)for(int z=1;z<N-1;z++){
            int i=index(x,y,z);
            field[i]=(grid.occupied[i]*4+grid.occupied[i-N*N]+grid.occupied[i+N*N]+
                grid.occupied[i-N]+grid.occupied[i+N]+grid.occupied[i-1]+grid.occupied[i+1])/10f;
        }
        // Avoid degenerate tetrahedra when a sampled scalar is exactly on the isosurface.
        for(int i=0;i<field.length;i++)if(field[i]==.5f)field[i]=.5001f;
        Builder out=new Builder();float[] values=new float[8];float[][] p=new float[8][3];
        int[] in=new int[4],outside=new int[4];
        for(int x=0;x<N-1;x++){
            if(Thread.currentThread().isInterrupted())throw new IllegalStateException("Cancelled");
            for(int y=0;y<N-1;y++)for(int z=0;z<N-1;z++){
                int count=0;
                for(int k=0;k<8;k++){int[] o=CORNERS[k];values[k]=field[index(x+o[0],y+o[1],z+o[2])];if(values[k]>.5f)count++;}
                if(count==0||count==8)continue;
                for(int k=0;k<8;k++){int[] o=CORNERS[k];p[k][0]=(float)(grid.origin[0]+(x+o[0])*STEP);p[k][1]=(float)(grid.origin[1]+(y+o[1])*STEP);p[k][2]=(float)(grid.origin[2]+(z+o[2])*STEP);}
                for(int[] tet:TETS){
                    int ni=0,no=0;
                    for(int k:tet){if(values[k]>.5f)in[ni++]=k;else outside[no++]=k;}
                    if(ni==0||no==0)continue;
                    if(ni==1||no==1){
                        int a=ni==1?in[0]:outside[0];int[] others=ni==1?outside:in;
                        out.triangle(interpolate(p[a],p[others[0]],values[a],values[others[0]]),
                            interpolate(p[a],p[others[1]],values[a],values[others[1]]),
                            interpolate(p[a],p[others[2]],values[a],values[others[2]]),p[in[0]]);
                    }else{
                        int a=in[0],b=in[1],c=outside[0],d=outside[1];
                        float[] ac=interpolate(p[a],p[c],values[a],values[c]),ad=interpolate(p[a],p[d],values[a],values[d]),
                            bc=interpolate(p[b],p[c],values[b],values[c]),bd=interpolate(p[b],p[d],values[b],values[d]);
                        out.triangle(ac,ad,bd,p[a]);out.triangle(ac,bd,bc,p[a]);
                    }
                }
            }
        }
        if(out.size<120||out.size>1_800_000)throw new IllegalArgumentException("Hull mesh outside supported complexity");
        return Arrays.copyOf(out.data,out.size);
    }
}
