package com.vavin.vl53live;

import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import org.opencv.android.OpenCVLoader;
import org.opencv.android.Utils;
import org.opencv.core.*;
import org.opencv.features2d.*;
import org.opencv.imgproc.Imgproc;
import java.io.*;
import java.util.*;

/** On-device sparse experiment. Never alters the original ARCore/ToF map. */
final class SparseReconstruction {
    private static final int MAX_FRAMES=80,MAX_FEATURES=1000,MAX_TRACKS=4000;
    private static final class View {
        final ScanSession.Rgb image;final SparseBundle.Camera camera;
        final Mat desc=new Mat();KeyPoint[] keys=new KeyPoint[0];int offset;
        View(ScanSession.Rgb f){
            image=f;camera=new SparseBundle.Camera(doubles(f.t),doubles(f.q),f.fx,f.fy,f.cx,f.cy);
        }
        void extract(SIFT sift){
            Bitmap bmp=BitmapFactory.decodeByteArray(image.jpeg,0,image.jpeg.length);
            if(bmp==null)throw new IllegalArgumentException("Invalid JPEG");
            Mat rgba=new Mat(),gray=new Mat(),mask=new Mat();MatOfKeyPoint kp=new MatOfKeyPoint();
            try{
                Utils.bitmapToMat(bmp,rgba);Imgproc.cvtColor(rgba,gray,Imgproc.COLOR_RGBA2GRAY);
                sift.detectAndCompute(gray,mask,kp,desc);keys=kp.toArray();
            }finally{bmp.recycle();rgba.release();gray.release();mask.release();kp.release();}
        }
    }
    private static double[] doubles(float[] f){double[] d=new double[f.length];for(int i=0;i<f.length;i++)d[i]=f[i];return d;}
    private static int root(int[] p,int i){while(i!=p[i]){p[i]=p[p[i]];i=p[i];}return i;}
    private static int[] ratios(BFMatcher matcher,Mat a,Mat b){
        int[] out=new int[a.rows()];Arrays.fill(out,-1);
        if(a.empty()||b.rows()<2)return out;
        List<MatOfDMatch> matches=new ArrayList<>();
        try{
            matcher.knnMatch(a,b,matches,2);
            for(MatOfDMatch m:matches){DMatch[] d=m.toArray();
                if(d.length>=2&&d[0].distance<.75*d[1].distance)out[d[0].queryIdx]=d[0].trainIdx;}
        }finally{for(Mat m:matches)m.release();}
        return out;
    }
    static final class Output {
        final List<View> views;final SparseBundle.Result result;
        Output(List<View> views,SparseBundle.Result result){this.views=views;this.result=result;}
        void poses(Writer w)throws IOException{
            w.write("image,timestamp_ns,x_m,y_m,z_m,qx,qy,qz,qw\n");
            for(View v:views){w.write(v.image.name()+","+v.image.ts);
                for(double x:v.camera.t)w.write(","+x);for(double x:v.camera.q)w.write(","+x);w.write("\n");}
        }
        void ply(Writer w)throws IOException{
            w.write("ply\nformat ascii 1.0\nelement vertex "+result.tracks.size()+"\nproperty float x\nproperty float y\nproperty float z\nend_header\n");
            for(SparseBundle.Track t:result.tracks)w.write(t.p[0]+" "+t.p[1]+" "+t.p[2]+"\n");
        }
        void report(Writer w)throws IOException{
            w.write("frames="+views.size()+"\ntracks="+result.tracks.size()+"\nchanged_poses="+result.changed+
                "\nmedian_reprojection_before_px="+result.before+"\nmedian_reprojection_after_px="+result.after+
                "\nTraining observations only; no absolute accuracy or independent validation claimed.\n");
        }
    }
    static Output run(List<ScanSession.Rgb> images){
        if(images.size()<3)throw new IllegalArgumentException("At least three RGB frames required");
        if(!OpenCVLoader.initLocal())throw new IllegalStateException("OpenCV initialization failed");
        List<View> views=new ArrayList<>();List<SparseBundle.Camera> cams=new ArrayList<>();
        SIFT sift=SIFT.create(MAX_FEATURES);BFMatcher matcher=BFMatcher.create(Core.NORM_L2,false);
        try{
            int count=Math.min(MAX_FRAMES,images.size()),n=0;
            for(int i=0;i<count;i++){
                if(Thread.currentThread().isInterrupted())throw new IllegalStateException("Cancelled");
                View v=new View(images.get(i*(images.size()-1)/(count-1)));views.add(v);cams.add(v.camera);
                v.offset=n;v.extract(sift);n+=v.keys.length;
            }
            int[] parent=new int[n];for(int i=0;i<n;i++)parent[i]=i;
            Map<Integer,BitSet> membership=new HashMap<>();
            for(int i=0;i<views.size();i++)for(int step:new int[]{1,2,4,8}){
                if(i+step>=views.size())continue;int j=i+step;
                View a=views.get(i),b=views.get(j);
                if(SparseBundle.norm(SparseBundle.sub(a.camera.t,b.camera.t))<.012)continue;
                int[] forward=ratios(matcher,a.desc,b.desc),reverse=ratios(matcher,b.desc,a.desc);
                for(int k=0;k<forward.length;k++){
                    int l=forward[k];if(l<0||l>=reverse.length||reverse[l]!=k)continue;
                    Point ap=a.keys[k].pt,bp=b.keys[l].pt;
                    SparseBundle.Obs oa=new SparseBundle.Obs(i,ap.x,ap.y),ob=new SparseBundle.Obs(j,bp.x,bp.y);
                    double[] p=SparseBundle.triangulate(cams,Arrays.asList(oa,ob));
                    if(p==null||SparseBundle.error(a.camera,oa,p)>3||SparseBundle.error(b.camera,ob,p)>3)continue;
                    int x=root(parent,a.offset+k),y=root(parent,b.offset+l);
                    if(x==y)continue;
                    BitSet sx=membership.get(x),sy=membership.get(y);
                    if(sx==null){sx=new BitSet();sx.set(i);}
                    if(sy==null){sy=new BitSet();sy.set(j);}
                    if(sx.intersects(sy))continue;
                    sx.or(sy);parent[y]=x;membership.put(x,sx);membership.remove(y);
                }
            }
            Map<Integer,List<SparseBundle.Obs>> groups=new HashMap<>();
            for(int i=0;i<views.size();i++){
                View v=views.get(i);
                for(int k=0;k<v.keys.length;k++){
                    int r=root(parent,v.offset+k);BitSet members=membership.get(r);
                    if(members==null||members.cardinality()<3)continue;
                    Point p=v.keys[k].pt;groups.computeIfAbsent(r,z->new ArrayList<>()).add(new SparseBundle.Obs(i,p.x,p.y));
                }
            }
            List<List<SparseBundle.Obs>> sorted=new ArrayList<>(groups.values());
            sorted.sort((a,b)->Integer.compare(b.size(),a.size()));
            List<SparseBundle.Track> tracks=new ArrayList<>();
            for(List<SparseBundle.Obs> obs:sorted){if(tracks.size()>=MAX_TRACKS)break;tracks.add(new SparseBundle.Track(obs));}
            return new Output(views,SparseBundle.optimize(cams,tracks));
        }finally{for(View v:views)v.desc.release();sift.clear();matcher.clear();}
    }
}
