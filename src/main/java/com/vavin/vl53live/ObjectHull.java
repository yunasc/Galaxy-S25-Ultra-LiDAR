package com.vavin.vl53live;

import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import org.opencv.android.OpenCVLoader;
import org.opencv.android.Utils;
import org.opencv.core.*;
import org.opencv.imgproc.Imgproc;
import java.io.*;
import java.util.*;
import java.util.function.IntConsumer;

/** Automatic centered-object reconstruction, after capture only. */
final class ObjectHull {
    static final class Result {
        final float[] mesh,filteredTof;
        final String report;
        Result(float[] mesh,float[] filteredTof,String report){this.mesh=mesh;this.filteredTof=filteredTof;this.report=report;}
        boolean accepted(){return mesh!=null;}
        void ply(Writer out)throws IOException{
            out.write("ply\nformat ascii 1.0\ncomment fused ToF points inside silhouette hull margin\nelement vertex "+filteredTof.length/3+"\nproperty float x\nproperty float y\nproperty float z\nend_header\n");
            for(int i=0;i<filteredTof.length;i+=3)out.write(filteredTof[i]+" "+filteredTof[i+1]+" "+filteredTof[i+2]+"\n");
        }
    }
    private static double[] doubles(float[] f){double[] d=new double[f.length];for(int i=0;i<f.length;i++)d[i]=f[i];return d;}
    private static SparseBundle.Camera camera(ScanSession.Rgb f,int w,int h){
        double sx=w/(double)f.width,sy=h/(double)f.height;
        return new SparseBundle.Camera(doubles(f.t),doubles(f.q),f.fx*sx,f.fy*sy,(f.cx+.5)*sx-.5,(f.cy+.5)*sy-.5);
    }
    static Result run(List<ScanSession.Rgb> frames,float[] cloud,IntConsumer progress){
        try{
            if(frames.size()<12)throw new IllegalArgumentException("Need at least 12 RGB frames");
            if(!OpenCVLoader.initLocal())throw new IllegalStateException("OpenCV unavailable");
            List<SparseBundle.Camera> cams=new ArrayList<>();
            for(ScanSession.Rgb f:frames)cams.add(camera(f,f.width,f.height));
            double[] center=VisualHull.target(cams);
            if(center==null)throw new IllegalArgumentException("Cannot locate centered object");
            List<VisualHull.View> views=new ArrayList<>();
            int count=Math.min(28,frames.size());
            for(int i=0;i<count;i++){
                if(Thread.currentThread().isInterrupted())throw new IllegalStateException("Cancelled");
                ScanSession.Rgb f=frames.get(i*(frames.size()-1)/(count-1));
                VisualHull.View v=segment(f,center);
                if(v!=null)views.add(v);
                progress.accept(5+(int)(32L*(i+1)/count));
            }
            progress.accept(40);
            VisualHull.Grid grid=VisualHull.carve(center,views);
            progress.accept(61);
            float[] mesh=VisualHull.mesh(grid);
            float[] selected=new float[cloud.length];int n=0;
            for(int i=0;i+2<cloud.length;i+=3)if(grid.contains(cloud[i],cloud[i+1],cloud[i+2],2)){
                selected[n++]=cloud[i];selected[n++]=cloud[i+1];selected[n++]=cloud[i+2];
            }
            // A silhouette alone is not a metric ground truth. Require some independent
            // fused depth support near the candidate before replacing the original scene.
            if(n/3<12)throw new IllegalArgumentException("Insufficient ToF support near visual hull");
            progress.accept(70);
            return new Result(mesh,Arrays.copyOf(selected,n),
                "accepted=true\nmethod=visual_hull\npose_source=ARCore_original\nusable_masks="+views.size()+"/"+count+
                "\nvoxels="+grid.count+"\nvoxel_step_m="+VisualHull.STEP+"\ntriangles="+mesh.length/12+
                "\ntof_points_inside_margin="+n/3+"\ntof_points_total="+cloud.length/3+
                "\ncenter_m="+Arrays.toString(center)+"\nOuter envelope only; no concavity or absolute accuracy guarantee.\n");
        }catch(RuntimeException|LinkageError e){
            return new Result(null,new float[0],"accepted=false\nfallback=original_tof\nreason="+e.getMessage()+"\n");
        }
    }
    private static VisualHull.View segment(ScanSession.Rgb f,double[] target){
        int w=Math.min(320,f.width),h=Math.max(1,Math.round(f.height*w/(float)f.width));
        SparseBundle.Camera c=camera(f,w,h);double[] uv=c.project(target);
        if(uv==null)return null;int x=(int)Math.round(uv[0]),y=(int)Math.round(uv[1]);
        if(x<16||y<16||x>=w-16||y>=h-16)return null;
        Bitmap bmp=BitmapFactory.decodeByteArray(f.jpeg,0,f.jpeg.length);
        if(bmp==null)return null;
        Mat rgba=new Mat(),small=new Mat(),bgr=new Mat(),lab=new Mat(),mask=new Mat(h,w,CvType.CV_8UC1),bg=new Mat(),fg=new Mat(),kernel=new Mat();
        try{
            Utils.bitmapToMat(bmp,rgba);Imgproc.resize(rgba,small,new Size(w,h),0,0,Imgproc.INTER_AREA);
            Imgproc.cvtColor(small,bgr,Imgproc.COLOR_RGBA2BGR);Imgproc.cvtColor(bgr,lab,Imgproc.COLOR_BGR2Lab);
            byte[] data=new byte[w*h*3];lab.get(0,0,data);
            int[][] sample=new int[3][169];int at=0;
            for(int j=y-6;j<=y+6;j++)for(int i=x-6;i<=x+6;i++){
                int k=(j*w+i)*3;for(int a=0;a<3;a++)sample[a][at]=data[k+a]&255;at++;
            }
            for(int[] a:sample)Arrays.sort(a);
            double l=sample[0][84],a=sample[1][84],b=sample[2][84];byte[] initial=new byte[w*h];
            int background=0;
            for(int i=0;i<initial.length;i++){
                double dl=((data[i*3]&255)-l)*.45,da=(data[i*3+1]&255)-a,db=(data[i*3+2]&255)-b;
                double d=dl*dl+da*da+db*db;
                initial[i]=(byte)(d>48*48?Imgproc.GC_BGD:d<22*22?Imgproc.GC_PR_FGD:Imgproc.GC_PR_BGD);
                if(initial[i]==Imgproc.GC_BGD)background++;
            }
            if(background<initial.length/50)return null;
            mask.put(0,0,initial);Imgproc.circle(mask,new Point(x,y),5,new Scalar(Imgproc.GC_FGD),-1);
            Imgproc.grabCut(bgr,mask,new Rect(),bg,fg,2,Imgproc.GC_INIT_WITH_MASK);
            mask.get(0,0,initial);
            // Retain the component connected to the projected target.
            byte[] connected=new byte[w*h];int[] queue=new int[w*h];
            int seed=y*w+x;if((initial[seed]&1)==0)return null;
            queue[0]=seed;connected[seed]=1;int tail=1;
            for(int i=0;i<tail;i++){
                int p=queue[i],px=p%w,py=p/w;
                for(int dy=-1;dy<=1;dy++)for(int dx=-1;dx<=1;dx++){
                    if(px+dx<0||px+dx>=w||py+dy<0||py+dy>=h)continue;
                    int k=p+dy*w+dx;
                    if(connected[k]==0&&(initial[k]&1)!=0){connected[k]=1;queue[tail++]=k;}
                }
            }
            if(tail<initial.length*.025||tail>initial.length*.75)return null;
            mask.put(0,0,connected);kernel.release();kernel=Imgproc.getStructuringElement(Imgproc.MORPH_RECT,new Size(5,5));
            Imgproc.dilate(mask,mask,kernel);mask.get(0,0,connected);
            return new VisualHull.View(c,w,h,connected);
        }finally{bmp.recycle();rgba.release();small.release();bgr.release();lab.release();mask.release();bg.release();fg.release();kernel.release();}
    }
}
