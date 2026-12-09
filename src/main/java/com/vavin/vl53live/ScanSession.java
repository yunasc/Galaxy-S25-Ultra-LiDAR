package com.vavin.vl53live;

import android.graphics.Bitmap;
import android.media.Image;
import java.io.*;
import java.nio.charset.StandardCharsets;
import java.util.*;
import java.util.zip.*;

/** Bounded, opt-in capture. RGB uses physical camera pose; depth uses display-oriented pose.
 * Keep measurement data before ScanMap filtering, not the fused geometry. */
final class ScanSession {
    private static final int MAX_RGB=180, MAX_DEPTH=20000, MAX_WIDTH=1280, MAX_BYTES=64*1024*1024;
    private final ArrayList<Rgb> rgb=new ArrayList<>();
    private final ArrayList<Depth> depth=new ArrayList<>();
    private int bytes, rgbDropped, depthDropped, rgbMissed;

    static final class Rgb {
        final long ts;
        final float[] t,q;
        final int width,height,epoch;
        final float fx,fy,cx,cy;
        final byte[] jpeg;
        final String source;
        Rgb(long ts,float[] t,float[] q,int w,int h,int epoch,float fx,float fy,float cx,float cy,byte[] jpeg,String source){
            this.ts=ts;this.t=t.clone();this.q=q.clone();width=w;height=h;this.epoch=epoch;
            this.fx=fx;this.fy=fy;this.cx=cx;this.cy=cy;this.jpeg=jpeg;this.source=source;
        }
        String name(){return "rgb/"+ts+".jpg";}
    }
    static final class Pixels {
        final int[] pixels;
        final int width,height,epoch;
        final long ts;
        final float[] t,q;
        final float fx,fy,cx,cy;
        final String source;
        boolean rawRgba;
        Pixels(int[] pixels,int width,int height,long ts,float[] t,float[] q,
                float fx,float fy,float cx,float cy,int epoch,String source,boolean rawRgba){
            this.pixels=pixels;this.width=width;this.height=height;this.ts=ts;this.t=t.clone();this.q=q.clone();
            this.fx=fx;this.fy=fy;this.cx=cx;this.cy=cy;this.epoch=epoch;this.source=source;this.rawRgba=rawRgba;
        }
        void toArgb(){
            if(rawRgba){RgbPixels.toArgb(pixels,java.nio.ByteOrder.nativeOrder()==java.nio.ByteOrder.LITTLE_ENDIAN);rawRgba=false;}
        }
        Rgb encode(){return captureCalibrated(pixels,width,height,ts,t,q,fx,fy,cx,cy,epoch,source);}
        PhotoMesh.Frame texture(){
            int w=PhotoMesh.W,h=PhotoMesh.H;
            float sx=w/(float)width,sy=h/(float)height;
            int[] small=RgbPixels.resize(pixels,width,height,w,h);
            return new PhotoMesh.Frame(ts,t,q,fx*sx,fy*sy,(cx+.5f)*sx-.5f,(cy+.5f)*sy-.5f,small);
        }
    }
    static final class Depth {
        final long ts,delta;
        final int[] mm,flags;
        final float[] t,q;
        final int epoch,far;
        final float fov;
        Depth(DepthFrame f,float[] t,float[] q,long delta,int epoch,int far,float fov){
            ts=f.timeNs;mm=f.mm.clone();flags=f.flags.clone();this.t=t.clone();this.q=q.clone();
            this.delta=delta;this.epoch=epoch;this.far=far;this.fov=fov;
        }
    }
    synchronized void reset(){rgb.clear();depth.clear();bytes=rgbDropped=depthDropped=rgbMissed=0;}
    synchronized boolean needsPhoto(float[] t,float[] q,long ts){
        if(rgb.size()>=MAX_RGB||bytes>=MAX_BYTES)return false;
        if(rgb.isEmpty())return true;
        Rgb last=rgb.get(rgb.size()-1);
        return ts-last.ts>=250_000_000L&&(ScanMap.distance(t,last.t)>=.015f||PoseGate.angle(q,last.q)>=5);
    }
    static Rgb capture(Image im,long ts,float[] t,float[] q,float[] f,float[] pp,int epoch){
        int sw=im.getWidth(),sh=im.getHeight();
        int w=Math.min(MAX_WIDTH,sw),h=Math.max(1,Math.round(sh*(w/(float)sw)));
        return capturePixels(PhotoCapture.rgb(im,w,h),w,h,sw,sh,ts,t,q,f,pp,epoch,"cpu");
    }
    static Rgb capturePixels(int[] pixels,int w,int h,int sw,int sh,long ts,float[] t,float[] q,float[] f,float[] pp,int epoch,String source){
        float sx=w/(float)sw,sy=h/(float)sh;
        return captureCalibrated(pixels,w,h,ts,t,q,f[0]*sx,f[1]*sy,(pp[0]+.5f)*sx-.5f,(pp[1]+.5f)*sy-.5f,epoch,source);
    }
    static Rgb captureCalibrated(int[] pixels,int w,int h,long ts,float[] t,float[] q,
            float fx,float fy,float cx,float cy,int epoch,String source){
        if(pixels==null)return null;
        Bitmap bmp=Bitmap.createBitmap(pixels,w,h,Bitmap.Config.ARGB_8888);
        try{
            ByteArrayOutputStream out=new ByteArrayOutputStream();
            if(!bmp.compress(Bitmap.CompressFormat.JPEG,95,out))return null;
            return new Rgb(ts,t,q,w,h,epoch,fx,fy,cx,cy,out.toByteArray(),source);
        }finally{bmp.recycle();}
    }
    synchronized void photo(Rgb f){
        if(rgb.size()>=MAX_RGB||bytes+f.jpeg.length>MAX_BYTES){rgbDropped++;return;}
        if(!rgb.isEmpty()&&f.ts<=rgb.get(rgb.size()-1).ts)return;
        rgb.add(f);bytes+=f.jpeg.length;
    }
    synchronized void depth(DepthFrame f,float[] t,float[] q,long delta,int epoch,int far,float fov){
        if(depth.size()>=MAX_DEPTH){depthDropped++;return;}
        depth.add(new Depth(f,t,q,delta,epoch,far,fov));
    }
    synchronized void photoMiss(){rgbMissed++;}
    synchronized String status(){return "Диагностика: RGB "+rgb.size()+"/"+MAX_RGB+" • ToF "+depth.size()+"/"+MAX_DEPTH+" • пропуски RGB "+rgbMissed;}
    synchronized Snapshot snapshot(){return new Snapshot(new ArrayList<>(rgb),new ArrayList<>(depth),rgbDropped,depthDropped);}
    static final class Snapshot {
        final List<Rgb> images;final List<Depth> depths;final int rgbDropped,depthDropped;
        Snapshot(List<Rgb> images,List<Depth> depths,int rgbDropped,int depthDropped){
            this.images=images;this.depths=depths;this.rgbDropped=rgbDropped;this.depthDropped=depthDropped;
        }
        private interface TextWriter{void write(Writer w)throws IOException;}
        private static void entry(ZipOutputStream zip,String path,TextWriter content)throws IOException{
            zip.putNextEntry(new ZipEntry(path));
            Writer w=new BufferedWriter(new OutputStreamWriter(zip,StandardCharsets.UTF_8));
            content.write(w);w.flush();zip.closeEntry();
        }
        private static void values(Writer w,float[] v)throws IOException{for(float x:v)w.write(","+x);}
        void write(OutputStream out,float[] extrinsics,boolean legacy,boolean atlas,boolean neural,boolean skip,
                   ScanMap.Snapshot cloud,float[] preview,float[] before,float[] after,boolean refine,String performance,ObjectHull.Result object)throws IOException{
            try(ZipOutputStream zip=new ZipOutputStream(out)){
                entry(zip,"metadata.json",w->{
                    w.write("{\"schema\":1,\"rgb_pose\":\"ARCore physical camera-to-anchor, xyzw, metres\","
                        +"\"tof_pose\":\"ARCore display-oriented camera-to-anchor, xyzw, metres\","
                        +"\"tof_depth\":\"decoded millimetres, 8x8, flags unverified\","
                        +"\"tof_extrinsics_mm_deg\":"+Arrays.toString(extrinsics)+","
                        +"\"legacy_tof\":"+legacy+",\"surface_atlas\":"+atlas+",\"neural_assist\":"+neural+","
                        +"\"skip_retopology\":"+skip+",\"rgb_count\":"+images.size()+",\"depth_count\":"+depths.size()+","
                        +"\"rgb_limit_rejections\":"+rgbDropped+",\"depth_limit_rejections\":"+depthDropped+"}\n");
                });
                entry(zip,"capture_performance.txt",w->w.write(performance));
                if(object!=null){
                    entry(zip,"object/report.txt",w->w.write(object.report));
                    if(object.accepted()){
                        entry(zip,"object/hull.obj",w->MeshExport.obj(w,object.mesh));
                        entry(zip,"object/tof_filtered.ply",object::ply);
                    }
                }
                entry(zip,"rgb.csv",w->{
                    w.write("image,timestamp_ns,epoch,width,height,fx,fy,cx,cy,x_m,y_m,z_m,qx,qy,qz,qw,source\n");
                    for(Rgb f:images){
                        w.write(f.name()+","+f.ts+","+f.epoch+","+f.width+","+f.height+","+f.fx+","+f.fy+","+f.cx+","+f.cy);
                        values(w,f.t);values(w,f.q);w.write(","+f.source+"\n");
                    }
                });
                entry(zip,"tof.csv",w->{
                    w.write("timestamp_ns,pose_delta_ns,epoch,far_mm,fov_deg,x_m,y_m,z_m,qx,qy,qz,qw");
                    for(int i=0;i<64;i++)w.write(",mm_"+i);
                    for(int i=0;i<64;i++)w.write(",flags_"+i);
                    w.write("\n");
                    for(Depth d:depths){
                        w.write(d.ts+","+d.delta+","+d.epoch+","+d.far+","+d.fov);
                        values(w,d.t);values(w,d.q);
                        for(int x:d.mm)w.write(","+x);
                        for(int x:d.flags)w.write(","+x);
                        w.write("\n");
                    }
                });
                for(Rgb f:images){zip.putNextEntry(new ZipEntry(f.name()));zip.write(f.jpeg);zip.closeEntry();}
                if(cloud.xyz.length>0)entry(zip,"reference/cloud.ply",w->ScanMap.ply(w,cloud));
                if(preview!=null&&preview.length>0)entry(zip,"reference/live.obj",w->MeshExport.obj(w,preview));
                if(before!=null&&before.length>0)entry(zip,"reference/pre_retopology.obj",w->MeshExport.obj(w,before));
                if(after!=null&&after.length>0)entry(zip,"reference/final.obj",w->MeshExport.obj(w,after));
                if(refine){
                    SparseReconstruction.Output result=null;
                    String failure=null;
                    try{result=SparseReconstruction.run(images);}
                    catch(RuntimeException|LinkageError e){failure=e.getClass().getSimpleName()+": "+e.getMessage();}
                    if(result!=null){
                        SparseReconstruction.Output r=result;
                        entry(zip,"sparse/poses.csv",r::poses);
                        entry(zip,"sparse/cloud.ply",r::ply);
                        entry(zip,"sparse/report.txt",r::report);
                    }else{
                        String message=failure;
                        entry(zip,"sparse/report.txt",w->w.write("Sparse refinement unavailable: "+message+"\n"));
                    }
                }
            }
        }
    }
}
