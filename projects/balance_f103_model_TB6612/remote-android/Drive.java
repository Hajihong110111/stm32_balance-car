package cn.feisi.pilot;

// No Android dependencies. Only a confirmed RC ON permits nonzero axes.
final class Drive {
    static final int IDLE=0, PRIME=1, WAIT=2, RUN=3, STOP=4, UNKNOWN=5;
    int state=IDLE, power=50, y, x;
    long since;
    boolean locked, balanceOnly, startSent;
    static final int PERIOD_MS=40, GAP_MS=300;
    boolean needRelease, moving;
    long lastFrame, peakGap, requestedAt, neutralUntil;
    boolean takingOver;
    boolean requestRemote(long now){
        if(state!=RUN || !balanceOnly || takingOver)return false;
        takingOver=true;
        requestedAt=now;
        return true;
    }
    boolean acceptRemote(long now){
        if(!takingOver || state!=RUN || !balanceOnly || now-requestedAt>=1500)return false;
        reset(RUN,now);
        balanceOnly=locked=false;
        neutralUntil=now+240;
        return true;
    }
    // A delayed BLE write can outlive the MCU's 350 ms watchdog. Never
    // replay a held stick after a gap. A real release must send neutral first.
    void checkGap(long now){
        if(state!=RUN || balanceOnly || locked)return;
        if(now-lastFrame>=GAP_MS && (moving || x!=0 || y!=0))needRelease=true;
    }
    void neutralWritten(boolean fingersUp){
        if(fingersUp && !moving && x==0 && y==0)needRelease=false;
    }
    // Apply the speed limit after the firmware's 8-count deadband. At low
    // limits keep the first nonzero command above integer RPM quantization.
    int throttle(){
        int m=Math.abs(y);
        if(m<=8)return 0;
        return Integer.signum(y)*(8+Math.max(4,Math.round((m-8)*power/100f)));
    }
    static int rpm(int wireY){
        return -Integer.signum(wireY)*Math.max(0,Math.abs(wireY)-8)*25/82;
    }
    void reset(int mode,long time) {
        takingOver=false; neutralUntil=0; state=mode; since=time; y=x=0; locked=true;
        lastFrame=time; peakGap=0; needRelease=moving=false;
    }
    boolean arm(long now) {
        if(state!=IDLE || y!=0 || x!=0) return false;
        startSent=false;
        reset(balanceOnly?WAIT:PRIME,now); return true;
    }
    void stop(long now) { reset(STOP,now); }
    boolean holdBalance(){
        if(state!=RUN || balanceOnly)return false;
        locked=true;
        x=y=0;
        return true;
    }
    boolean resumeControl(){
        if(state!=RUN || balanceOnly || !locked || moving || needRelease)return false;
        x=y=0;
        locked=false;
        return true;
    }
    void reply(String line,long now) {
        if(state==WAIT && startSent && line.equals(balanceOnly?"BAL start":"RC ON")){
            reset(RUN,now); locked=balanceOnly;
        }
        if((line.equals("RC OFF") || line.equals("BAL stop")) && state!=PRIME) reset(IDLE,now);
    }
    void limit(long now) {
        if(state==WAIT && now-since>1800) stop(now);
        if(state==STOP && now-since>1200) reset(UNKNOWN,now);
    }
    byte[] packet(long time) {
        limit(time);
        if(state==IDLE || state==UNKNOWN)return null;
        if(state==STOP && (balanceOnly || time-since>=450))return new byte[]{'S',10};
        if(balanceOnly){
            if(state!=WAIT || startSent)return null;
            startSent=true;
            return new byte[]{'B',10};
        }
        if(state==PRIME && time-since>=200) reset(WAIT,time);
        if(state==WAIT)startSent=true;
        checkGap(time);
        if(state==RUN && !locked)peakGap=Math.max(peakGap,time-lastFrame);
        lastFrame=time;
        boolean active=state==RUN && !locked && !needRelease && time>=neutralUntil;
        int speed=active?throttle():0;
        int turn=active?-x:0; // This chassis has opposite steering polarity.
        moving=speed!=0 || turn!=0;
        return new byte[]{(byte)0xA5,0,(byte)speed,(byte)turn,0,(byte)power,
            (byte)((state==RUN || state==WAIT)?1:0),0x5A};
    }
}
