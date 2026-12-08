package com.vavin.vl53live;

import java.util.*;

/** Sparse alternating bundle refinement with fixed intrinsics and metric ARCore priors.
 * Coordinates: camera-to-world OpenGL, image pixels top-left, metres. No native dependency. */
final class SparseBundle {
    static final class Camera {
        final double[] t,q,t0,q0;
        final double fx,fy,cx,cy;
        Camera(double[] t,double[] q,double fx,double fy,double cx,double cy){
            this.t=t.clone();this.q=unit(q);t0=this.t.clone();q0=this.q.clone();
            this.fx=fx;this.fy=fy;this.cx=cx;this.cy=cy;
        }
        double[] ray(double x,double y){return unit(rotate(q,new double[]{(x-cx)/fx,-(y-cy)/fy,-1}));}
        double[] project(double[] p){
            double[] v=rotate(new double[]{-q[0],-q[1],-q[2],q[3]},sub(p,t));
            if(v[2]>=-.03)return null;
            return new double[]{cx-fx*v[0]/v[2],cy+fy*v[1]/v[2]};
        }
        Camera copy(){return new Camera(t,q,fx,fy,cx,cy);}
    }
    static final class Obs{
        final int camera;final double x,y;
        Obs(int camera,double x,double y){this.camera=camera;this.x=x;this.y=y;}
    }
    static final class Track{
        final List<Obs> obs;double[] p;
        Track(List<Obs> obs){this.obs=obs;}
    }
    static final class Result{
        final List<Track> tracks;final double before,after;final int changed;
        Result(List<Track> tracks,double before,double after,int changed){this.tracks=tracks;this.before=before;this.after=after;this.changed=changed;}
    }
    static double dot(double[] a,double[] b){double s=0;for(int i=0;i<a.length;i++)s+=a[i]*b[i];return s;}
    static double norm(double[] a){return Math.sqrt(dot(a,a));}
    static double[] sub(double[] a,double[] b){double[] c=a.clone();for(int i=0;i<a.length;i++)c[i]-=b[i];return c;}
    static double[] unit(double[] a){double n=norm(a);double[] b=a.clone();if(n>0)for(int i=0;i<a.length;i++)b[i]/=n;return b;}
    static double[] mul(double[] a,double[] b){return new double[]{
        a[3]*b[0]+a[0]*b[3]+a[1]*b[2]-a[2]*b[1],
        a[3]*b[1]-a[0]*b[2]+a[1]*b[3]+a[2]*b[0],
        a[3]*b[2]+a[0]*b[1]-a[1]*b[0]+a[2]*b[3],
        a[3]*b[3]-a[0]*b[0]-a[1]*b[1]-a[2]*b[2]};}
    static double[] rotate(double[] q,double[] p){
        double[] r=mul(mul(q,new double[]{p[0],p[1],p[2],0}),new double[]{-q[0],-q[1],-q[2],q[3]});
        return new double[]{r[0],r[1],r[2]};
    }
    static double[] solve(double[][] a,double[] b){
        int n=b.length;double[][] m=new double[n][n+1];
        for(int i=0;i<n;i++){System.arraycopy(a[i],0,m[i],0,n);m[i][n]=b[i];}
        for(int i=0;i<n;i++){
            int k=i;for(int j=i+1;j<n;j++)if(Math.abs(m[j][i])>Math.abs(m[k][i]))k=j;
            double[] row=m[i];m[i]=m[k];m[k]=row;
            double v=m[i][i];if(!Double.isFinite(v)||Math.abs(v)<1e-10)return null;
            for(int j=i;j<=n;j++)m[i][j]/=v;
            for(k=0;k<n;k++)if(k!=i){v=m[k][i];for(int j=i;j<=n;j++)m[k][j]-=v*m[i][j];}
        }
        double[] x=new double[n];for(int i=0;i<n;i++)x[i]=m[i][n];return x;
    }
    static double error(Camera c,Obs o,double[] p){
        double[] v=c.project(p);return v==null?1e6:Math.hypot(v[0]-o.x,v[1]-o.y);
    }
    static double[] triangulate(List<Camera> cams,List<Obs> obs){
        double[][] a=new double[3][3];double[] b=new double[3];
        double[] first=null;double angle=0;
        for(Obs o:obs){
            Camera c=cams.get(o.camera);double[] d=c.ray(o.x,o.y);
            if(first==null)first=d;else angle=Math.max(angle,Math.acos(Math.max(-1,Math.min(1,dot(first,d)))));
            for(int i=0;i<3;i++)for(int j=0;j<3;j++){
                double v=(i==j?1:0)-d[i]*d[j];a[i][j]+=v;b[i]+=v*c.t[j];
            }
        }
        if(angle<Math.toRadians(1.0))return null;
        double[] p=solve(a,b);
        if(p==null)return null;
        for(Obs o:obs)if(norm(sub(p,cams.get(o.camera).t))>4||cams.get(o.camera).project(p)==null)return null;
        return p;
    }
    private static double huber(double e){return e<=2?e*e:4*e-4;}
    private static void set(double[] dst,double[] src){System.arraycopy(src,0,dst,0,dst.length);}
    private static void move(Camera c,double[] t,double[] q,double[] d,double scale){
        for(int i=0;i<3;i++)c.t[i]=t[i]+d[i]*scale;
        double[] delta=unit(new double[]{.5*d[3]*scale,.5*d[4]*scale,.5*d[5]*scale,1});
        set(c.q,unit(mul(delta,q)));
    }
    private static double[] prior(Camera c){
        double[] q=mul(c.q,new double[]{-c.q0[0],-c.q0[1],-c.q0[2],c.q0[3]});
        double sign=q[3]<0?-1:1;
        return new double[]{c.t[0]-c.t0[0],c.t[1]-c.t0[1],c.t[2]-c.t0[2],2*sign*q[0],2*sign*q[1],2*sign*q[2]};
    }
    private static final double[] PRIOR={10000,10000,10000,2500,2500,2500};
    private static double objective(Camera c,List<Track> tracks,int index){
        double sum=0;for(Track tr:tracks)for(Obs o:tr.obs)if(o.camera==index)sum+=huber(error(c,o,tr.p));
        double[] d=prior(c);for(int i=0;i<6;i++)sum+=PRIOR[i]*d[i]*d[i];return sum;
    }
    private static boolean refineCamera(Camera c,List<Track> tracks,int index){
        double[][] a=new double[6][6];double[] b=new double[6];
        double[] t=c.t.clone(),q=c.q.clone(),pr=prior(c);int count=0;
        for(Track tr:tracks)for(Obs o:tr.obs)if(o.camera==index){
            double[] v=c.project(tr.p);if(v==null)continue;
            double[] residual={v[0]-o.x,v[1]-o.y};double e=norm(residual);
            if(e>12)continue;
            double weight=Math.min(1,2/Math.max(.001,e));double[][] j=new double[2][6];
            for(int k=0;k<6;k++){
                double[] step=new double[6];step[k]=1e-5;move(c,t,q,step,1);
                double[] u=c.project(tr.p);set(c.t,t);set(c.q,q);
                if(u!=null){j[0][k]=(u[0]-v[0])/1e-5;j[1][k]=(u[1]-v[1])/1e-5;}
            }
            for(int k=0;k<6;k++){b[k]-=weight*(j[0][k]*residual[0]+j[1][k]*residual[1]);
                for(int l=0;l<6;l++)a[k][l]+=weight*(j[0][k]*j[0][l]+j[1][k]*j[1][l]);}
            count++;
        }
        if(count<12)return false;
        for(int k=0;k<6;k++){a[k][k]+=PRIOR[k]+1;b[k]-=PRIOR[k]*pr[k];}
        double[] d=solve(a,b);if(d==null)return false;
        double start=objective(c,tracks,index);
        for(double scale=1;scale>=.125;scale*=.5){
            move(c,t,q,d,scale);
            double[] p=prior(c);
            if(norm(Arrays.copyOfRange(p,0,3))<=.03&&norm(Arrays.copyOfRange(p,3,6))<=Math.toRadians(4)
                &&objective(c,tracks,index)<start)return true;
        }
        set(c.t,t);set(c.q,q);return false;
    }
    private static double median(List<Camera> cams,List<Track> tracks){
        double[] e=new double[tracks.stream().mapToInt(t->t.obs.size()).sum()];int i=0;
        for(Track tr:tracks)for(Obs o:tr.obs)e[i++]=error(cams.get(o.camera),o,tr.p);
        if(i==0)return Double.NaN;Arrays.sort(e);return e[i/2];
    }
    static Result optimize(List<Camera> cams,List<Track> candidate){
        List<Track> tracks=new ArrayList<>();
        for(Track t:candidate){
            if(t.obs.size()<3)continue;
            t.p=triangulate(cams,t.obs);
            if(t.p!=null&&t.obs.stream().allMatch(o->error(cams.get(o.camera),o,t.p)<=5))tracks.add(t);
        }
        double before=median(cams,tracks);
        if(tracks.size()<20)return new Result(tracks,before,before,0);
        List<List<Track>> perCamera=new ArrayList<>();
        for(Camera c:cams)perCamera.add(new ArrayList<>());
        for(Track t:tracks)for(Obs o:t.obs)perCamera.get(o.camera).add(t);
        for(int round=0;round<6&&!Thread.currentThread().isInterrupted();round++){
            for(int i=1;i<cams.size();i++)refineCamera(cams.get(i),perCamera.get(i),i);
            for(Track t:tracks){
                double[] p=triangulate(cams,t.obs);if(p==null)continue;
                double old=0,next=0;
                for(Obs o:t.obs){Camera c=cams.get(o.camera);old+=huber(error(c,o,t.p));next+=huber(error(c,o,p));}
                if(next<old)t.p=p;
            }
        }
        double after=median(cams,tracks);
        if(!(after<=before)){
            for(Camera c:cams){set(c.t,c.t0);set(c.q,c.q0);}
            for(Track t:tracks)t.p=triangulate(cams,t.obs);
            after=before;
        }
        int changed=0;for(Camera c:cams)if(norm(sub(c.t,c.t0))>1e-5||Math.abs(dot(c.q,c.q0))<.9999999)changed++;
        return new Result(tracks,before,after,changed);
    }
}
