package com.vavin.vl53live;

import java.util.*;

public final class VisualHullRegression {
    private static void check(boolean ok,String message){if(!ok)throw new AssertionError(message);}
    public static void main(String[] args){
        List<SparseBundle.Camera> cameras=new ArrayList<>();
        List<VisualHull.View> views=new ArrayList<>();
        int w=160,h=120;
        for(int i=0;i<16;i++){
            double a=2*Math.PI*i/16;
            SparseBundle.Camera c=new SparseBundle.Camera(new double[]{.4*Math.sin(a),0,.4*Math.cos(a)},
                new double[]{0,Math.sin(a/2),0,Math.cos(a/2)},140,140,79.5,59.5);
            cameras.add(c);
            byte[] mask=new byte[w*h];
            for(int y=0;y<h;y++)for(int x=0;x<w;x++){
                double[] d=c.ray(x,y);double t=-SparseBundle.dot(c.t,d);
                double dist=SparseBundle.dot(c.t,c.t)-t*t;
                if(t>0&&dist<=.045*.045)mask[y*w+x]=1;
            }
            views.add(new VisualHull.View(c,w,h,mask));
        }
        double[] target=VisualHull.target(cameras);
        check(target!=null&&SparseBundle.norm(target)<1e-8,"center intersection");
        VisualHull.Grid grid=VisualHull.carve(target,views);
        check(grid.contains(0,0,0,0),"object centre retained");
        check(!grid.contains(.1f,0,0,0)&&!grid.contains(0,.1f,0,0),"background removed");
        float[] mesh=VisualHull.mesh(grid);
        check(mesh.length>120&&mesh.length%12==0,"triangles");
        for(int i=0;i<mesh.length;i+=4)
            for(int k=0;k<3;k++)check(Float.isFinite(mesh[i+k])&&Math.abs(mesh[i+k])<.065,"bounded mesh");
        try{VisualHull.carve(target,views.subList(0,4));throw new AssertionError("insufficient coverage");}
        catch(IllegalArgumentException expected){}
        List<VisualHull.View> same=new ArrayList<>();
        for(int i=0;i<12;i++)same.add(views.get(0));
        try{VisualHull.carve(target,same);throw new AssertionError("same-side coverage");}
        catch(IllegalArgumentException expected){}
        System.out.println("VisualHull regression passed: "+grid.count+" voxels; "+mesh.length/12+" triangles");
    }
}
