package com.vavin.vl53live;

import java.util.Locale;

/** One in-flight keyframe; deliberately favour continuous tracking over RGB throughput. */
final class CaptureBudget {
    private int requested,width,slowStreak,attempts,failures,busySkips,downgrades,workers;
    private long next,interval,captureTotal,captureMax,workerTotal,workerMax;
    synchronized void reset(int cap){
        requested=width=cap==512||cap==1280?cap:960;
        next=0;interval=350_000_000L;
        slowStreak=attempts=failures=busySkips=downgrades=workers=0;
        captureTotal=captureMax=workerTotal=workerMax=0;
    }
    synchronized int width(){return width;}
    synchronized boolean tryStart(long ts,boolean busy){
        if(ts<next)return false;
        if(busy){busySkips++;next=ts+100_000_000L;return false;}
        attempts++;next=ts+interval;return true;
    }
    synchronized void captureFinished(long ns,boolean success){
        captureTotal+=ns;captureMax=Math.max(captureMax,ns);
        if(!success)failures++;
        if(ns>20_000_000L)slowStreak++;else slowStreak=0;
        if(slowStreak>=2){
            int reduced=width>960?960:512;
            if(reduced<width){width=reduced;downgrades++;}
            interval=Math.min(900_000_000L,interval+150_000_000L);
            slowStreak=0;
        }
    }
    synchronized void workerFinished(long ns){workers++;workerTotal+=ns;workerMax=Math.max(workerMax,ns);}
    synchronized String report(){
        return String.format(Locale.US,"requested_width=%d\nfinal_width_cap=%d\ninterval_ms=%.1f\n"+
            "capture_attempts=%d\ncapture_failures=%d\nbusy_skips=%d\nresolution_downgrades=%d\n"+
            "capture_mean_ms=%.3f\ncapture_max_ms=%.3f\nworker_frames=%d\nworker_mean_ms=%.3f\nworker_max_ms=%.3f\n",
            requested,width,interval/1e6,attempts,failures,busySkips,downgrades,
            captureTotal/1e6/Math.max(1,attempts),captureMax/1e6,workers,workerTotal/1e6/Math.max(1,workers),workerMax/1e6);
    }
}
