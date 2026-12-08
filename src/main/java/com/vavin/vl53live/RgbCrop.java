package com.vavin.vl53live;

/** CPU image crop within the affine GPU UV mapping; normalized bounds refer to image edges. */
final class RgbCrop {
    final float left,top,right,bottom;
    final int width,height;
    private RgbCrop(float l,float t,float r,float b,int w,int h){
        left=l;top=t;right=r;bottom=b;width=w;height=h;
    }
    static RgbCrop calculate(float[] uv,int iw,int ih,int tw,int th,int maxWidth){
        if(uv.length!=8||Math.min(Math.min(iw,ih),Math.min(tw,th))<2||maxWidth<2)return null;
        for(float v:uv)if(!Float.isFinite(v))return null;
        // Reject non-affine transforms: a single pinhole calibration would not describe them.
        for(int k=0;k<2;k++)if(Math.abs(uv[k]+uv[6+k]-uv[2+k]-uv[4+k])>0.001f)return null;
        float[] center={(uv[0]+uv[6])*.5f,(uv[1]+uv[7])*.5f};
        float[] dx={uv[2]-uv[0],uv[3]-uv[1]},dy={uv[4]-uv[0],uv[5]-uv[1]};
        float scale=1;
        for(int k=0;k<2;k++){
            float margin=1f/(k==0?tw:th), room=Math.min(center[k]-margin,1-margin-center[k]);
            if(room<=0)return null;
            float radius=(Math.abs(dx[k])+Math.abs(dy[k]))*.5f;
            if(radius>1e-8f)scale=Math.min(scale,room/radius);
        }
        if(scale<.25f)return null;
        float half=.5f*scale;
        double nativeW=Math.hypot(dx[0]*tw,dx[1]*th)*scale;
        double nativeH=Math.hypot(dy[0]*tw,dy[1]*th)*scale;
        // Preserve the CPU image aspect ratio, bounded by actual available texture samples.
        double factor=Math.min(Math.min(nativeW/iw,nativeH/ih),maxWidth/(double)iw);
        int w=(int)Math.floor(iw*factor),h=(int)Math.floor(ih*factor);
        if(w<64||h<64)return null;
        return new RgbCrop(.5f-half,.5f-half,.5f+half,.5f+half,w,h);
    }
    float fx(float f,int original){return f*width/((right-left)*original);}
    float fy(float f,int original){return f*height/((bottom-top)*original);}
    float cx(float p,int original){return (p+.5f-left*original)*width/((right-left)*original)-.5f;}
    float cy(float p,int original){return (p+.5f-top*original)*height/((bottom-top)*original)-.5f;}
}
