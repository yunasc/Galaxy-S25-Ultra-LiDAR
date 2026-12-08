package com.vavin.vl53live;
import java.util.Arrays;

public final class CaptureRegression {
    private static void check(boolean ok,String msg){if(!ok)throw new AssertionError(msg);}
    public static void main(String[] args){
        int[] le={0xff332211},be={0x112233ff};
        RgbPixels.toArgb(le,true);RgbPixels.toArgb(be,false);
        check(le[0]==0xff112233&&be[0]==le[0],"RGBA endian conversion");
        int[] small=RgbPixels.resize(new int[]{1,2,3,4,5,6,7,8},4,2,2,1);
        check(Arrays.equals(small,new int[]{6,8}),"pixel centre resampling");
        CaptureBudget b=new CaptureBudget();b.reset(1280);
        check(b.tryStart(1,false),"initial frame");
        b.captureFinished(25_000_000L,true);
        check(!b.tryStart(100_000_000L,false),"cadence");
        check(!b.tryStart(400_000_000L,true),"busy skip");
        check(b.tryStart(600_000_000L,false),"resume");
        b.captureFinished(25_000_000L,true);
        check(b.width()==960,"first downgrade");
        check(b.tryStart(1_200_000_000L,false),"next frame");
        b.captureFinished(35_000_000L,true);
        check(b.tryStart(1_800_000_000L,false),"next frame");
        b.captureFinished(35_000_000L,true);
        check(b.width()==512,"second downgrade");
        b.workerFinished(30_000_000L);
        check(b.report().contains("busy_skips=1")&&b.report().contains("resolution_downgrades=2"),"telemetry");
        b.reset(512);check(b.width()==512&&b.report().contains("capture_attempts=0"),"reset");
        System.out.println("Capture regression passed");
    }
}
