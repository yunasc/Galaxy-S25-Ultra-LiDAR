package com.vavin.vl53live;
import java.util.*;

public final class ReconstructionRegression {
    private static void check(boolean ok,String message){if(!ok)throw new AssertionError(message);}
    public static void main(String[] args){
        RgbCrop c=RgbCrop.calculate(new float[]{-.1f,0,1.1f,0,-.1f,1,1.1f,1},640,480,1280,720,1280);
        check(c!=null&&c.left>.08f&&c.right<.92f,"UV crop");
        check(Math.abs(c.cx(319.5f,640)-(c.width-1)*.5)<.001,"principal point");
        check(c.width<=1280&&c.height<=720,"native dimensions");
        check(RgbCrop.calculate(new float[]{0,0,1,0,0,1,.8f,1},640,480,1280,720,1280)==null,"nonaffine");
        double[] identity={0,0,0,1};
        List<SparseBundle.Camera> truth=new ArrayList<>(),initial=new ArrayList<>();
        for(int i=0;i<5;i++){
            double[] p={i*.04,0,0};
            truth.add(new SparseBundle.Camera(p,identity,500,500,320,240));
            initial.add(new SparseBundle.Camera(new double[]{p[0],i==0?0:.004*Math.sin(i),0},identity,500,500,320,240));
        }
        List<SparseBundle.Track> tracks=new ArrayList<>();
        for(int i=0;i<80;i++){
            double[] p={-.16+(i%10)*.035,-.10+(i/10)*.025,-.55-.03*(i%3)};
            List<SparseBundle.Obs> obs=new ArrayList<>();
            for(int j=0;j<truth.size();j++){
                double[] xy=truth.get(j).project(p);
                obs.add(new SparseBundle.Obs(j,xy[0],xy[1]));
            }
            double[] rebuilt=SparseBundle.triangulate(truth,obs);
            check(rebuilt!=null&&SparseBundle.norm(SparseBundle.sub(p,rebuilt))<1e-6,"triangulation");
            tracks.add(new SparseBundle.Track(obs));
        }
        SparseBundle.Result r=SparseBundle.optimize(initial,tracks);
        check(r.tracks.size()==80,"track count");
        check(r.after<r.before&&r.changed>0,"pose refinement reduces reprojection");
        check(SparseBundle.norm(initial.get(0).t)==0,"fixed first pose");
        System.out.println("Reconstruction regression passed: "+r.before+" -> "+r.after+" px");
    }
}
