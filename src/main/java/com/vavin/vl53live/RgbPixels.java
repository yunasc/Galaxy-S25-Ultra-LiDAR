package com.vavin.vl53live;

/** Pixel conversion and resampling independent of Android; runs off the GL thread in diagnostics. */
final class RgbPixels {
    static void toArgb(int[] p,boolean littleEndian){
        for(int i=0;i<p.length;i++){
            int v=p[i];
            p[i]=littleEndian?0xff000000|((v&255)<<16)|(v&0xff00)|((v>>>16)&255):
                0xff000000|((v>>>8)&0xffffff);
        }
    }
    static int[] resize(int[] src,int sw,int sh,int w,int h){
        if(sw==w&&sh==h)return src.clone();
        int[] out=new int[w*h];
        for(int y=0;y<h;y++){
            int sy=Math.min(sh-1,(int)((y+.5)*sh/h));
            for(int x=0;x<w;x++){
                int sx=Math.min(sw-1,(int)((x+.5)*sw/w));
                out[y*w+x]=src[sy*sw+sx];
            }
        }
        return out;
    }
}
