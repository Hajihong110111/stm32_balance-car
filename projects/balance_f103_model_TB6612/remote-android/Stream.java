package cn.feisi.pilot;

import java.util.ArrayDeque;

// BLE notifications may split a UART packet anywhere, including inside a value.
final class Stream {
    static final class Sample {
        final long time,utc;
        final int tick,flags,age;
        final float[] v;
        static int word(byte[] b,int i){return (short)((b[i]&255)|(b[i+1]<<8));}
        Sample(byte[] b,long now){
            time=now;utc=System.currentTimeMillis();
            tick=word(b,1)&65535;flags=b[18]&255;
            age=b[17]==-1?-1:(b[17]&255)*5;
            v=new float[]{word(b,3)/100f,word(b,5)/100f,word(b,7)/10f,b[16],
                          word(b,9)/10f,word(b,11)/10f,word(b,13)/100f,b[15]};
        }
        String csv(){
            StringBuilder line=new StringBuilder().append(utc).append(',').append(time).append(',').append(tick);
            for(float x:v)line.append(',').append(x);
            return line.append(',').append(age).append(',').append(flags).append('\n').toString();
        }
    }
    static final String HEADER="utc_ms,phone_elapsed_ms,mcu_ms16,angle_deg,target_deg,rpm,target_rpm,left_pwm_pct,right_pwm_pct,speed_integral,requested_rpm,stick_age_ms,flags\n";
    final ArrayDeque<Sample> log=new ArrayDeque<>();
    private final byte[] frame=new byte[20];
    private int used;
    int bad,gaps;
    Sample latest;
    void disconnect(){used=0;latest=null;}
    String feed(byte[] data,long t){
        StringBuilder text=new StringBuilder();
        for(byte x:data){
            if(used==0 && (x&255)!=250){
                if(x==10 || x==13 || (x>=32 && x<=126))text.append((char)x);
                continue;
            }
            frame[used++]=x;
            if(used!=20)continue;
            used=0;
            byte check=0;
            for(byte y:frame)check^=y;
            if(check!=0){
                bad++;
                for(int i=1;i<20;i++)if((frame[i]&255)==250){
                    used=20-i;System.arraycopy(frame,i,frame,0,used);break;
                }
                continue;
            }
            if(latest!=null && t-latest.time>150)gaps++;
            latest=new Sample(frame,t);
            if(log.size()>=12000)log.removeFirst();
            log.addLast(latest);
        }
        return text.toString();
    }
}
